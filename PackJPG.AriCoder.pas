{==============================================================================
  PackJPG.AriCoder  -  Delphi port of aricoder.h / aricoder.cpp (packJPG v5.x)

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Contents
    TPjgSymbol        low/high/scale triple            (C++ struct symbol)
    TPjgTableS        context table for TPjgModelS     (C++ struct table_s)
    TPjgTable         context table for TPjgModelB     (C++ struct table)
    TPjgAriBitWriter  bit sink used by the encoder     (C++ ArithmeticBitWriter)
    TPjgAriEncoder    arithmetic encoder               (C++ ArithmeticEncoder)
    TPjgAriDecoder    arithmetic decoder               (C++ ArithmeticDecoder)
    TPjgModelS        universal statistical model      (C++ model_s)
    TPjgModelB        binary statistical model         (C++ model_b)
    EncodeAri / DecodeAri / ShiftModel  (the C++ free functions/templates)

  IMPORTANT
    Range and overflow checking are switched OFF for this unit. The coder
    relies on 32 bit unsigned wraparound exactly as the C++ does; with $Q+
    a Delphi debug build would raise EIntOverflow inside encode/decode.

  Memory
    The C++ tables free their children in ~table()/~table_s(). Here the
    destructors do the same, so freeing contexts[1] and contexts[0] frees the
    whole tree, just like the original.
 ==============================================================================}
unit PackJPG.AriCoder;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-} // no overflow checking - the coder depends on uint32 wraparound
{$R-} // no range checking in the hot loops
{$B-} // short circuit boolean evaluation
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF}, PackJPG.BitOps;

const
  // Must never be above 31.
  CODER_USE_BITS = 31;
  CODER_LIMIT100 = Cardinal(1) shl CODER_USE_BITS;   // $80000000
  CODER_LIMIT025 = CODER_LIMIT100 div 4;             // $20000000
  CODER_LIMIT050 = (CODER_LIMIT100 div 4) * 2;       // $40000000
  CODER_LIMIT075 = (CODER_LIMIT100 div 4) * 3;       // $60000000
  CODER_MAXSCALE = CODER_LIMIT025 - 1;
  ESCAPE_SYMBOL  = CODER_LIMIT025;

  // Upper bound on the escape chain in DecodeAri (see comment there).
  MAX_ESCAPES = 64;

type
  { Symbol range handed between model and coder. Passed by var everywhere,
    which is the Pascal equivalent of the C++ 'symbol*'. }
  PPjgSymbol = ^TPjgSymbol;
  TPjgSymbol = record
    LowCount: Cardinal;
    HighCount: Cardinal;
    Scale: Cardinal;
  end;

{==============================================================================
  Context tables
 ==============================================================================}

  { Table used by TPjgModelS. Counts is empty until the table is first
    totalized - Length(Counts) = 0 is the C++ counts.empty(). }
  TPjgTableS = class
  public
    Counts: array of Word;
    Links: array of TPjgTableS;
    MaxCount: Word;    // speedup info for TotalizeTable
    MaxSymbol: Word;
    destructor Destroy; override;
    procedure RescaleTable;
    procedure RecursiveFlush;
  end;

  { Table used by TPjgModelB (binary: always two counts). }
  TPjgTable = class
  public
    Counts: array of Word;
    Links: array of TPjgTable;
    Scale: Cardinal;
    destructor Destroy; override;
    procedure CheckCounts;
    procedure RescaleTable;
    procedure RecursiveFlush;
  end;

{==============================================================================
  TPjgAriBitWriter - the encoder's private bit sink
 ==============================================================================}

  TPjgAriBitWriter = class
  private
    FData: TBytes;
    FCount: Integer;
    FCurrByte: Byte;
    FCurrBit: Integer;
    procedure Push(B: Byte); inline;
  public
    constructor Create(ASizeHint: Integer = 0);
    procedure WriteBit(Bit: Byte); inline;
    procedure WriteNZeroBits(N: Integer);
    procedure WriteNOneBits(N: Integer);
    procedure Pad;
    function GetData: TBytes;
  end;

{==============================================================================
  Arithmetic encoder / decoder
 ==============================================================================}

  TPjgAriEncoder = class
  private
    FFinalized: Boolean;
    FWriter: TPjgWriter;
    FBitWriter: TPjgAriBitWriter;
    // arithmetic coding variables
    FCLow: Cardinal;
    FCHigh: Cardinal;
    FCStep: Cardinal;
    FNrBits: Cardinal;
  public
    constructor Create(AWriter: TPjgWriter);
    destructor Destroy; override;
    procedure Encode(const S: TPjgSymbol);
    // Flushes the final bits into the writer. Called automatically by the
    // destructor if not called explicitly.
    procedure Finalize;
  end;

  TPjgAriDecoder = class
  private
    FReader: TPjgReader;
    FBByte: Byte;
    FCBit: Integer;
    FExhausted: Boolean;
    FCorrupt: Boolean;
    // arithmetic coding variables
    FCCode: Cardinal;
    FCLow: Cardinal;
    FCHigh: Cardinal;
    FCStep: Cardinal;
    function ReadBit: Byte; inline;
  public
    constructor Create(AReader: TPjgReader);
    function DecodeCount(const S: TPjgSymbol): Cardinal;
    procedure Decode(const S: TPjgSymbol);
    procedure MarkCorrupt;
    // True once the input ran out. Normal at the end of a valid stream.
    property IsExhausted: Boolean read FExhausted;
    // True when a decode gave up on a stream it cannot make progress on.
    // Unlike IsExhausted this always means bad input.
    property IsCorrupt: Boolean read FCorrupt;
  end;

{==============================================================================
  TPjgModelS - universal statistical model

  boundaries:
    AMaxSymbol  1 <= max_s <= 1024
    AMaxContext 1 <= max_c <= 1024
    AMaxOrder  -1 <= max_o <= 4
    ACountLimit 2 <= c_lim <= 4096
  This can get memory hungry fast; max_s = max_c = 256 with max_o = 4 would
  be far too much.
 ==============================================================================}

  TPjgModelS = class
  private
    FMaxSymbol: Integer;
    FMaxContext: Integer;
    FMaxOrder: Integer;
    FMaxCount: Integer;
    FCurrentOrder: Integer;
    FSb0Count: Integer;
    FTotals: array of Cardinal;
    FScoreboard: array of Boolean;
    FContexts: array of TPjgTableS;
    procedure TotalizeTable(Context: TPjgTableS);
  public
    constructor Create(AMaxSymbol, AMaxContext, AMaxOrder, ACountLimit: Integer);
    destructor Destroy; override;

    // Pass -1 to reset the model without updating any statistics.
    procedure UpdateModel(Symbol: Integer);
    procedure ShiftContext(C: Integer);
    procedure FlushModel;
    // Excludes every symbol above C from the next coding step.
    procedure ExcludeSymbols(C: Integer);

    // Encoding: returns 1 when an escape was coded instead of the symbol.
    function ConvertIntToSymbol(C: Integer; var S: TPjgSymbol): Integer;
    // Decoding: fills S.Scale, then map a count back to a symbol.
    procedure GetSymbolScale(var S: TPjgSymbol);
    function ConvertSymbolToInt(Count: Cardinal; var S: TPjgSymbol): Integer;
  end;

{==============================================================================
  TPjgModelB - binary statistical model (symbols are 0 and 1 only)
 ==============================================================================}

  TPjgModelB = class
  private
    FMaxContext: Integer;
    FMaxOrder: Integer;
    FMaxCount: Integer;
    FContexts: array of TPjgTable;
  public
    constructor Create(AMaxContext, AMaxOrder, ACountLimit: Integer);
    destructor Destroy; override;

    procedure UpdateModel(Symbol: Integer);
    procedure ShiftContext(C: Integer);
    procedure FlushModel;

    function ConvertIntToSymbol(C: Integer; var S: TPjgSymbol): Integer;
    procedure GetSymbolScale(var S: TPjgSymbol);
    function ConvertSymbolToInt(Count: Cardinal; var S: TPjgSymbol): Integer;
  end;

{==============================================================================
  Generic encode/decode helpers (the C++ inline free functions)
 ==============================================================================}

procedure EncodeAri(Encoder: TPjgAriEncoder; Model: TPjgModelS; C: Integer); overload;
function DecodeAri(Decoder: TPjgAriDecoder; Model: TPjgModelS): Integer; overload;
procedure EncodeAri(Encoder: TPjgAriEncoder; Model: TPjgModelB; C: Integer); overload;
function DecodeAri(Decoder: TPjgAriDecoder; Model: TPjgModelB): Integer; overload;

// Replacements for the C++ variadic shift_model template. packJPG only ever
// shifts two or three contexts at a time.
procedure ShiftModel(Model: TPjgModelS; C1, C2: Integer); overload;
procedure ShiftModel(Model: TPjgModelS; C1, C2, C3: Integer); overload;
procedure ShiftModel(Model: TPjgModelB; C1, C2: Integer); overload;
procedure ShiftModel(Model: TPjgModelB; C1, C2, C3: Integer); overload;

implementation

{==============================================================================
  TPjgTableS
 ==============================================================================}

destructor TPjgTableS.Destroy;
var
  I: Integer;
begin
  for I := 0 to High(Links) do
    if Links[I] <> nil then
      Links[I].Free;
  inherited Destroy;
end;

procedure TPjgTableS.RescaleTable;
var
  I, LstSymbol: Integer;
begin
  // Nothing to do if counts has not been set.
  if Length(Counts) = 0 then
    Exit;

  // Scale the table by bitshifting each count.
  LstSymbol := MaxSymbol;
  for I := 0 to LstSymbol - 1 do
    Counts[I] := Counts[I] shr 1;

  // Also rescale the table's max count.
  MaxCount := MaxCount shr 1;

  // Seek the new last symbol.
  I := LstSymbol - 1;
  while I >= 0 do
  begin
    if Counts[I] > 0 then
      Break;
    Dec(I);
  end;
  MaxSymbol := Word(I + 1);
end;

procedure TPjgTableS.RecursiveFlush;
var
  I: Integer;
begin
  for I := 0 to High(Links) do
    if Links[I] <> nil then
      Links[I].RecursiveFlush;
  RescaleTable;
end;

{==============================================================================
  TPjgTable
 ==============================================================================}

destructor TPjgTable.Destroy;
var
  I: Integer;
begin
  for I := 0 to High(Links) do
    if Links[I] <> nil then
      Links[I].Free;
  inherited Destroy;
end;

procedure TPjgTable.CheckCounts;
begin
  // Check if counts are available, create them if not.
  if Length(Counts) = 0 then
  begin
    SetLength(Counts, 2);
    Counts[0] := 1;
    Counts[1] := 1;
    Scale := 2;
  end;
end;

procedure TPjgTable.RescaleTable;
begin
  // Do nothing if counts is not set.
  if Length(Counts) = 0 then
    Exit;

  // Bitshift each count, being careful not to let one become zero.
  Counts[0] := Counts[0] shr 1;
  if Counts[0] = 0 then
    Counts[0] := 1;
  Counts[1] := Counts[1] shr 1;
  if Counts[1] = 0 then
    Counts[1] := 1;
  Scale := Cardinal(Counts[0]) + Cardinal(Counts[1]);
end;

procedure TPjgTable.RecursiveFlush;
var
  I: Integer;
begin
  for I := 0 to High(Links) do
    if Links[I] <> nil then
      Links[I].RecursiveFlush;
  RescaleTable;
end;

{==============================================================================
  TPjgAriBitWriter
 ==============================================================================}

constructor TPjgAriBitWriter.Create(ASizeHint: Integer);
begin
  inherited Create;
  FCurrByte := 0;
  FCurrBit := 0;
  FCount := 0;
  if ASizeHint > 0 then
    SetLength(FData, ASizeHint);
end;

procedure TPjgAriBitWriter.Push(B: Byte);
var
  Cap: Integer;
begin
  Cap := Length(FData);
  if FCount >= Cap then
  begin
    if Cap < 1024 then
      Cap := 1024
    else
      Cap := Cap * 2;
    SetLength(FData, Cap);
  end;
  FData[FCount] := B;
  Inc(FCount);
end;

procedure TPjgAriBitWriter.WriteBit(Bit: Byte);
begin
  // Add the bit at the last position.
  FCurrByte := Byte((FCurrByte shl 1) or Bit);
  Inc(FCurrBit);
  if FCurrBit = 8 then
  begin
    Push(FCurrByte);
    FCurrBit := 0;
  end;
end;

procedure TPjgAriBitWriter.WriteNZeroBits(N: Integer);
var
  RemainingBits: Integer;
begin
  if N + FCurrBit >= 8 then
  begin
    RemainingBits := 8 - FCurrBit;
    Dec(N, RemainingBits);
    FCurrByte := Byte(FCurrByte shl RemainingBits);
    Push(FCurrByte);
    FCurrBit := 0;
  end;

  while N >= 8 do
  begin
    Push(0);
    Dec(N, 8);
  end;

  FCurrByte := Byte(FCurrByte shl N);
  Inc(FCurrBit, N);
end;

procedure TPjgAriBitWriter.WriteNOneBits(N: Integer);
const
  ALL_ONES = $FF;
var
  RemainingBits: Integer;
begin
  if N + FCurrBit >= 8 then
  begin
    RemainingBits := 8 - FCurrBit;
    Dec(N, RemainingBits);
    FCurrByte := Byte(FCurrByte shl RemainingBits);
    FCurrByte := FCurrByte or Byte(ALL_ONES shr (8 - RemainingBits));
    Push(FCurrByte);
    FCurrBit := 0;
  end;

  while N >= 8 do
  begin
    Push(ALL_ONES);
    Dec(N, 8);
  end;

  FCurrByte := Byte((FCurrByte shl N) or Byte(ALL_ONES shr (8 - N)));
  Inc(FCurrBit, N);
end;

procedure TPjgAriBitWriter.Pad;
begin
  while FCurrBit > 0 do
    WriteBit(0);
end;

function TPjgAriBitWriter.GetData: TBytes;
begin
  SetLength(Result, FCount);
  if FCount > 0 then
    Move(FData[0], Result[0], FCount);
end;

{==============================================================================
  TPjgAriEncoder
 ==============================================================================}

constructor TPjgAriEncoder.Create(AWriter: TPjgWriter);
begin
  inherited Create;
  FWriter := AWriter;
  FBitWriter := TPjgAriBitWriter.Create;
  FFinalized := False;
  FCLow := 0;
  FCHigh := CODER_LIMIT100 - 1;
  FCStep := 0;
  FNrBits := 0;
end;

destructor TPjgAriEncoder.Destroy;
begin
  if not FFinalized then
    Finalize;
  FBitWriter.Free;
  inherited Destroy;
end;

procedure TPjgAriEncoder.Finalize;
begin
  if FFinalized then
    Exit;

  // Because clow < CODER_LIMIT050 and chigh >= CODER_LIMIT050 there are only
  // two possible cases here.
  if FCLow < CODER_LIMIT025 then
  begin
    FBitWriter.WriteBit(0);
    FBitWriter.WriteBit(1);
    FBitWriter.WriteNOneBits(Integer(FNrBits));
    FNrBits := 0;
  end
  else
    // case b), clow >= CODER_LIMIT025
    FBitWriter.WriteBit(1);
  // done - trailing zeroes are auto-read by the decoder

  FBitWriter.Pad; // pad the code with zeroes
  FWriter.Write(FBitWriter.GetData);

  FFinalized := True;
end;

procedure TPjgAriEncoder.Encode(const S: TPjgSymbol);
var
  CLowLocal, CHighLocal: Cardinal;
begin
  // Local copies of clow/chigh for cache performance.
  CLowLocal := FCLow;
  CHighLocal := FCHigh;

  // Update steps, low count, high count.
  FCStep := (CHighLocal - CLowLocal + 1) div S.Scale;
  CHighLocal := CLowLocal + (FCStep * S.HighCount) - 1;
  CLowLocal := CLowLocal + (FCStep * S.LowCount);

  // e3 scaling is performed for speed and to avoid underflows: if both low
  // and high are in the same half, one bit can be safely shifted out.
  while (CLowLocal >= CODER_LIMIT050) or (CHighLocal < CODER_LIMIT050) do
  begin
    if CHighLocal < CODER_LIMIT050 then
    begin
      // both are below, so a 0 can be shifted out
      FBitWriter.WriteBit(0);
      // shift out remaining e3 bits
      FBitWriter.WriteNOneBits(Integer(FNrBits));
      FNrBits := 0;
    end
    else
    begin
      // if the first wasn't the case, it's clow >= CODER_LIMIT050
      FBitWriter.WriteBit(1);
      CLowLocal := CLowLocal and (CODER_LIMIT050 - 1);
      CHighLocal := CHighLocal and (CODER_LIMIT050 - 1);
      // shift out remaining e3 bits
      FBitWriter.WriteNZeroBits(Integer(FNrBits));
      FNrBits := 0;
    end;
    CLowLocal := CLowLocal shl 1;
    CHighLocal := CHighLocal shl 1;
    Inc(CHighLocal);
  end;

  // e3 scaling, to make sure there is enough space between low and high
  while (CLowLocal >= CODER_LIMIT025) and (CHighLocal < CODER_LIMIT075) do
  begin
    Inc(FNrBits);
    CLowLocal := CLowLocal and (CODER_LIMIT025 - 1);
    CHighLocal := CHighLocal xor (CODER_LIMIT025 + CODER_LIMIT050);
    CLowLocal := CLowLocal shl 1;
    CHighLocal := CHighLocal shl 1;
    Inc(CHighLocal);
  end;

  FCLow := CLowLocal;
  FCHigh := CHighLocal;
end;

{==============================================================================
  TPjgAriDecoder
 ==============================================================================}

constructor TPjgAriDecoder.Create(AReader: TPjgReader);
var
  I: Integer;
begin
  inherited Create;
  FReader := AReader;
  FBByte := 0;
  FCBit := 0;
  FExhausted := False;
  FCorrupt := False;
  FCCode := 0;
  FCLow := 0;
  FCHigh := CODER_LIMIT100 - 1;
  FCStep := 0;

  // The code buffer has to be filled before decoding can start.
  for I := 0 to CODER_USE_BITS - 1 do
    FCCode := (FCCode shl 1) or ReadBit;
end;

function TPjgAriDecoder.ReadBit: Byte;
begin
  // Read in a new byte if needed.
  if FCBit = 0 then
  begin
    if not FReader.TryReadByte(FBByte) then
    begin
      FBByte := 0;       // no more data left in the stream
      FExhausted := True;
    end;
    FCBit := 8;
  end;

  Dec(FCBit);
  Result := (FBByte shr FCBit) and 1;
end;

function TPjgAriDecoder.DecodeCount(const S: TPjgSymbol): Cardinal;
begin
  // Update cstep, needed to remove the symbol from the stream later.
  FCStep := ((FCHigh - FCLow) + 1) div S.Scale;
  // Return the count, needed to decode the symbol from the statistical model.
  Result := (FCCode - FCLow) div FCStep;
end;

procedure TPjgAriDecoder.Decode(const S: TPjgSymbol);
var
  CCodeLocal, CLowLocal, CHighLocal: Cardinal;
begin
  // No actual decoding takes place here - that happens in the statistical
  // model. The symbol only has to be removed from the stream. cstep is
  // already up to date from DecodeCount.
  CCodeLocal := FCCode;
  CLowLocal := FCLow;
  CHighLocal := CLowLocal + (FCStep * S.HighCount) - 1;
  CLowLocal := CLowLocal + (FCStep * S.LowCount);

  while (CLowLocal >= CODER_LIMIT050) or (CHighLocal < CODER_LIMIT050) do
  begin
    if CLowLocal >= CODER_LIMIT050 then
    begin
      CLowLocal := CLowLocal and (CODER_LIMIT050 - 1);
      CHighLocal := CHighLocal and (CODER_LIMIT050 - 1);
      CCodeLocal := CCodeLocal and (CODER_LIMIT050 - 1);
    end; // if the first wasn't the case, it's chigh < CODER_LIMIT050
    CLowLocal := CLowLocal shl 1;
    CHighLocal := CHighLocal shl 1;
    Inc(CHighLocal);
    CCodeLocal := CCodeLocal shl 1;
    CCodeLocal := CCodeLocal or ReadBit;
  end;

  // e3 scaling, to make sure there is enough space between low and high
  while (CLowLocal >= CODER_LIMIT025) and (CHighLocal < CODER_LIMIT075) do
  begin
    CLowLocal := CLowLocal and (CODER_LIMIT025 - 1);
    CHighLocal := CHighLocal xor (CODER_LIMIT025 + CODER_LIMIT050);
    CCodeLocal := CCodeLocal - CODER_LIMIT025;
    CLowLocal := CLowLocal shl 1;
    CHighLocal := CHighLocal shl 1;
    Inc(CHighLocal);
    CCodeLocal := CCodeLocal shl 1;
    CCodeLocal := CCodeLocal or ReadBit;
  end;

  FCHigh := CHighLocal;
  FCLow := CLowLocal;
  FCCode := CCodeLocal;
end;

procedure TPjgAriDecoder.MarkCorrupt;
begin
  FCorrupt := True;
end;

{==============================================================================
  TPjgModelS
 ==============================================================================}

constructor TPjgModelS.Create(AMaxSymbol, AMaxContext, AMaxOrder, ACountLimit: Integer);
var
  I: Integer;
  NullTable, StartTable: TPjgTableS;
begin
  inherited Create;
  FMaxSymbol := AMaxSymbol;
  FMaxContext := AMaxContext;
  FMaxOrder := AMaxOrder + 1;
  FMaxCount := ACountLimit;

  FCurrentOrder := AMaxOrder + 1;
  FSb0Count := AMaxSymbol;

  SetLength(FTotals, AMaxSymbol + 2);
  SetLength(FScoreboard, AMaxSymbol);          // zero filled by SetLength
  SetLength(FContexts, AMaxOrder + 3);

  // Set up the null table: all probabilities are 1.
  NullTable := TPjgTableS.Create;
  SetLength(NullTable.Counts, FMaxSymbol);
  for I := 0 to FMaxSymbol - 1 do
    NullTable.Counts[I] := 1;
  NullTable.MaxCount := 1;
  NullTable.MaxSymbol := Word(FMaxSymbol);

  // Set up the start table.
  StartTable := TPjgTableS.Create;
  SetLength(StartTable.Links, FMaxContext);

  FContexts[0] := NullTable;
  FContexts[1] := StartTable;

  // Build the initial 'normal' tables.
  for I := 2 to FMaxOrder do
  begin
    FContexts[I] := TPjgTableS.Create;
    // Build forward links.
    if I < FMaxOrder then
      SetLength(FContexts[I].Links, FMaxContext);
    FContexts[I - 1].Links[0] := FContexts[I];
  end;
end;

destructor TPjgModelS.Destroy;
begin
  // Freeing the start table frees every 'normal' table below it.
  if Length(FContexts) > 1 then
    FContexts[1].Free;
  if Length(FContexts) > 0 then
    FContexts[0].Free;
  inherited Destroy;
end;

procedure TPjgModelS.UpdateModel(Symbol: Integer);
var
  LocalOrder: Integer;
  Context: TPjgTableS;
  Count: Word;
begin
  // Only contexts that were actually used to encode the symbol get their
  // counts updated.
  if Symbol >= 0 then
  begin
    if FCurrentOrder < 1 then
      LocalOrder := 1
    else
      LocalOrder := FCurrentOrder;

    while LocalOrder <= FMaxOrder do
    begin
      Context := FContexts[LocalOrder];
      // Every context in this range has been totalized already, so Counts is
      // set; the guard costs nothing and keeps malformed input in bounds.
      if Length(Context.Counts) = 0 then
        SetLength(Context.Counts, FMaxSymbol);

      Count := Context.Counts[Symbol] + 1;
      Context.Counts[Symbol] := Count;
      // Store side information for TotalizeTable.
      if Count > Context.MaxCount then
        Context.MaxCount := Count;
      if Word(Symbol + 1) > Context.MaxSymbol then
        Context.MaxSymbol := Word(Symbol + 1);
      // If the count went above the maximum, rescale (scale factor 2).
      if Count = FMaxCount then
        Context.RescaleTable;

      Inc(LocalOrder);
    end;
  end;

  // Reset scoreboard and current order.
  FCurrentOrder := FMaxOrder;
  if FMaxSymbol > 0 then
    FillChar(FScoreboard[0], FMaxSymbol * SizeOf(Boolean), 0);
  FSb0Count := FMaxSymbol;
end;

procedure TPjgModelS.ShiftContext(C: Integer);
var
  I: Integer;
  Context: TPjgTableS;
begin
  // Shifting is not possible if max_order is below 1 or the context index is
  // negative.
  if (FMaxOrder < 2) or (C < 0) then
    Exit;

  // Fix #33: clamp c to max_context - 1. Links has max_context entries but
  // callers may pass larger values (e.g. ctx_eobx up to 255 when max_context
  // is only 8), which would read out of bounds.
  if C >= FMaxContext then
    C := FMaxContext - 1;

  for I := FMaxOrder downto 2 do
  begin
    // This is the new current order context.
    Context := FContexts[I - 1].Links[C];

    // Check if the context exists, build it if needed.
    if Context = nil then
    begin
      Context := TPjgTableS.Create;
      // Build links to higher order tables unless this is a max order context.
      if I < FMaxOrder then
        SetLength(Context.Links, FMaxContext);
      FContexts[I - 1].Links[C] := Context;
    end;

    FContexts[I] := Context;
  end;
end;

procedure TPjgModelS.FlushModel;
begin
  FContexts[1].RecursiveFlush;
end;

procedure TPjgModelS.ExcludeSymbols(C: Integer);
var
  I: Integer;
begin
  // Exclusions are back to normal after UpdateModel is used.
  C := C + 1;
  if C >= FMaxSymbol then
    Exit;
  for I := C to FMaxSymbol - 1 do
    if not FScoreboard[I] then
      Dec(FSb0Count);
  FillChar(FScoreboard[C], (FMaxSymbol - C) * SizeOf(Boolean), 1);
end;

function TPjgModelS.ConvertIntToSymbol(C: Integer; var S: TPjgSymbol): Integer;
var
  Context: TPjgTableS;
begin
  // Search symbol c in the current context table, return scale plus low and
  // high counts.
  Context := FContexts[FCurrentOrder];
  TotalizeTable(Context);

  S.Scale := FTotals[0];

  // Check if that symbol exists in the current table, send an escape if not.
  if Context.Counts[C] > 0 then
  begin
    S.LowCount := FTotals[C + 2];
    S.HighCount := FTotals[C + 1];
    Exit(0);
  end;

  // Return high and low count for the escape symbol.
  S.LowCount := FTotals[1];
  S.HighCount := FTotals[0];
  // Fix #41: clamp current_order at 0 (null table) so malformed input cannot
  // drive it out of bounds.
  if FCurrentOrder > 0 then
    Dec(FCurrentOrder);
  Result := 1;
end;

procedure TPjgModelS.GetSymbolScale(var S: TPjgSymbol);
begin
  // Fix #41: a malformed file can drive current_order negative via repeated
  // escape symbols.
  if FCurrentOrder < 0 then
    FCurrentOrder := 0;
  TotalizeTable(FContexts[FCurrentOrder]);
  S.Scale := FTotals[0];
end;

function TPjgModelS.ConvertSymbolToInt(Count: Cardinal; var S: TPjgSymbol): Integer;
var
  C: Integer;
begin
  // Go through the totals table and find the symbol matching the count.
  C := 1;
  while C < Length(FTotals) do
  begin
    if Count >= FTotals[C] then
      Break;
    Inc(C);
  end;

  // Set up the current symbol. Such a symbol is guaranteed to exist, and the
  // search started at index 1 so C - 1 cannot go out of bounds.
  S.LowCount := FTotals[C];
  S.HighCount := FTotals[C - 1];

  // C = 1 is the escape case.
  if C = 1 then
  begin
    // Fix #41: clamp current_order at 0 (null table).
    if FCurrentOrder > 0 then
      Dec(FCurrentOrder);
    Exit(Integer(ESCAPE_SYMBOL));
  end;

  // C is not 1 and is positive, so this is nonnegative.
  Result := C - 2;
end;

procedure TPjgModelS.TotalizeTable(Context: TPjgTableS);
var
  I, LocalSymb: Integer;
  CurrTotal: Cardinal;
  CurrCount: Word;
  EscProb: Cardinal;
begin
  // Update exclusion is used, so this has to be done every time; the escape
  // probability calculation happens here too.
  //
  // Accumulated counts must never exceed CODER_MAXSCALE. Since that is 2^29
  // this cannot realistically happen and is not checked.

  if Length(Context.Counts) > 0 then
  begin
    // Locally store the current fill/symbol count.
    LocalSymb := FSb0Count;

    // Set the last symbol of the totals to zero.
    I := Context.MaxSymbol - 1;
    FTotals[I + 2] := 0;

    CurrTotal := 0;

    // Go backwards through the whole counts table and accumulate counts,
    // leaving space at the beginning for the escape symbol.
    while I >= 0 do
    begin
      // Only count the probability if the symbol is not scoreboard-excluded.
      if not FScoreboard[I] then
      begin
        CurrCount := Context.Counts[I];
        if CurrCount > 0 then
        begin
          CurrTotal := CurrTotal + CurrCount;
          // Exclude the symbol from the scoreboard.
          FScoreboard[I] := True;
          Dec(FSb0Count);
        end;
      end;
      FTotals[I + 1] := CurrTotal;
      Dec(I);
    end;

    // Escape probability calculation.
    if LocalSymb = FSb0Count then
      EscProb := 1
    else if FSb0Count = 0 then
      EscProb := 0
    else
    begin
      EscProb := Cardinal(FSb0Count) * Cardinal(LocalSymb - FSb0Count);
      EscProb := EscProb div (Cardinal(LocalSymb) * Cardinal(Context.MaxCount));
      Inc(EscProb);
    end;

    // Include the escape probability in the totals table.
    FTotals[0] := FTotals[1] + EscProb;
  end
  else
  begin
    // Counts are not set yet: set them up for the current table.
    SetLength(Context.Counts, FMaxSymbol);
    // Totals table holds the escape probability only.
    FTotals[0] := 1;
    FTotals[1] := 0;
  end;
end;

{==============================================================================
  TPjgModelB
 ==============================================================================}

constructor TPjgModelB.Create(AMaxContext, AMaxOrder, ACountLimit: Integer);
var
  I: Integer;
  NullTable, StartTable: TPjgTable;
begin
  inherited Create;
  FMaxContext := AMaxContext;
  FMaxOrder := AMaxOrder + 1;
  FMaxCount := ACountLimit;

  SetLength(FContexts, AMaxOrder + 3);

  // Set up the null table.
  NullTable := TPjgTable.Create;
  SetLength(NullTable.Counts, 2);
  NullTable.Counts[0] := 1;
  NullTable.Counts[1] := 1;
  NullTable.Scale := 2;

  // Set up the start table.
  StartTable := TPjgTable.Create;
  SetLength(StartTable.Links, FMaxContext);

  FContexts[0] := NullTable;
  FContexts[1] := StartTable;

  // Build the initial 'normal' tables.
  for I := 2 to FMaxOrder do
  begin
    FContexts[I] := TPjgTable.Create;
    if I < FMaxOrder then
      SetLength(FContexts[I].Links, FMaxContext);
    FContexts[I - 1].Links[0] := FContexts[I];
  end;
end;

destructor TPjgModelB.Destroy;
begin
  if Length(FContexts) > 1 then
    FContexts[1].Free;
  if Length(FContexts) > 0 then
    FContexts[0].Free;
  inherited Destroy;
end;

procedure TPjgModelB.UpdateModel(Symbol: Integer);
var
  Context: TPjgTable;
begin
  // Use -1 to reset without updating statistics.
  Context := FContexts[FMaxOrder];

  // Only contexts that were actually used to encode the symbol get updated.
  if (Symbol >= 0) and (FMaxOrder >= 0) then
  begin
    Context.CheckCounts;
    Inc(Context.Counts[Symbol]);
    Inc(Context.Scale);
    // If the count went above the maximum, rescale (scale factor 2).
    if Context.Counts[Symbol] >= FMaxCount then
      Context.RescaleTable;
  end;
end;

procedure TPjgModelB.ShiftContext(C: Integer);
var
  I: Integer;
  Context: TPjgTable;
begin
  if (FMaxOrder < 2) or (C < 0) then
    Exit;

  // Fix #33: clamp c to max_context - 1 (same fix as TPjgModelS.ShiftContext).
  if C >= FMaxContext then
    C := FMaxContext - 1;

  for I := FMaxOrder downto 2 do
  begin
    Context := FContexts[I - 1].Links[C];

    if Context = nil then
    begin
      Context := TPjgTable.Create;
      if I < FMaxOrder then
        SetLength(Context.Links, FMaxContext);
      FContexts[I - 1].Links[C] := Context;
    end;

    FContexts[I] := Context;
  end;
end;

procedure TPjgModelB.FlushModel;
begin
  FContexts[1].RecursiveFlush;
end;

function TPjgModelB.ConvertIntToSymbol(C: Integer; var S: TPjgSymbol): Integer;
var
  Context: TPjgTable;
begin
  Context := FContexts[FMaxOrder];
  Context.CheckCounts;

  S.Scale := Context.Scale;

  if C = 0 then
  begin
    S.LowCount := 0;
    S.HighCount := Context.Counts[0];
  end
  else
  begin
    S.LowCount := Context.Counts[0];
    S.HighCount := Context.Scale;
  end;

  Result := 1;
end;

procedure TPjgModelB.GetSymbolScale(var S: TPjgSymbol);
var
  Context: TPjgTable;
begin
  Context := FContexts[FMaxOrder];
  Context.CheckCounts;
  S.Scale := Context.Scale;
end;

function TPjgModelB.ConvertSymbolToInt(Count: Cardinal; var S: TPjgSymbol): Integer;
var
  Context: TPjgTable;
  Counts0: Cardinal;
begin
  Context := FContexts[FMaxOrder];
  Context.CheckCounts;
  Counts0 := Context.Counts[0];

  if Count < Counts0 then
  begin
    S.LowCount := 0;
    S.HighCount := Counts0;
    Result := 0;
  end
  else
  begin
    S.LowCount := Counts0;
    S.HighCount := S.Scale;
    Result := 1;
  end;
end;

{==============================================================================
  Generic encode/decode helpers
 ==============================================================================}

procedure EncodeAri(Encoder: TPjgAriEncoder; Model: TPjgModelS; C: Integer);
var
  S: TPjgSymbol;
  Esc: Integer;
begin
  repeat
    Esc := Model.ConvertIntToSymbol(C, S);
    Encoder.Encode(S);
  until Esc = 0;
  Model.UpdateModel(C);
end;

function DecodeAri(Decoder: TPjgAriDecoder; Model: TPjgModelS): Integer;
var
  S: TPjgSymbol;
  Count: Cardinal;
  C: Integer;
  Escapes: Integer;
begin
  // Bound the escape chain. Each ESCAPE drops the model one order, so a valid
  // stream escapes at most max_order + 2 times before reaching the order that
  // always has the symbol. On a truncated stream the reader feeds zeroes
  // forever and the chain never ends - that is a CPU denial of service for
  // any host decoding untrusted .pjg input. MAX_ESCAPES is far above anything
  // a legitimate stream reaches and far below where it costs anything.
  Escapes := 0;
  repeat
    Model.GetSymbolScale(S);
    Count := Decoder.DecodeCount(S);
    C := Model.ConvertSymbolToInt(Count, S);
    Decoder.Decode(S);
    if C = Integer(ESCAPE_SYMBOL) then
    begin
      Inc(Escapes);
      if Escapes > MAX_ESCAPES then
      begin
        Decoder.MarkCorrupt;
        Exit(0); // caller bails on IsCorrupt; the model is left untouched
      end;
    end;
  until C <> Integer(ESCAPE_SYMBOL);
  Model.UpdateModel(C);
  Result := C;
end;

procedure EncodeAri(Encoder: TPjgAriEncoder; Model: TPjgModelB; C: Integer);
var
  S: TPjgSymbol;
begin
  Model.ConvertIntToSymbol(C, S);
  Encoder.Encode(S);
  Model.UpdateModel(C);
end;

function DecodeAri(Decoder: TPjgAriDecoder; Model: TPjgModelB): Integer;
var
  S: TPjgSymbol;
  Count: Cardinal;
  C: Integer;
begin
  Model.GetSymbolScale(S);
  Count := Decoder.DecodeCount(S);
  C := Model.ConvertSymbolToInt(Count, S);
  Decoder.Decode(S);
  Model.UpdateModel(C);
  Result := C;
end;

procedure ShiftModel(Model: TPjgModelS; C1, C2: Integer);
begin
  Model.ShiftContext(C1);
  Model.ShiftContext(C2);
end;

procedure ShiftModel(Model: TPjgModelS; C1, C2, C3: Integer);
begin
  Model.ShiftContext(C1);
  Model.ShiftContext(C2);
  Model.ShiftContext(C3);
end;

procedure ShiftModel(Model: TPjgModelB; C1, C2: Integer);
begin
  Model.ShiftContext(C1);
  Model.ShiftContext(C2);
end;

procedure ShiftModel(Model: TPjgModelB; C1, C2, C3: Integer);
begin
  Model.ShiftContext(C1);
  Model.ShiftContext(C2);
  Model.ShiftContext(C3);
end;

end.
