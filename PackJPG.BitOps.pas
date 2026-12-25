{==============================================================================
  PackJPG.BitOps  -  Delphi port of bitops.h / bitops.cpp (packJPG v5.x)

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Contents
    TPjgBitReader   bitwise reading from a memory block   (C++ BitReader)
    TPjgBitWriter   bitwise writing into a growing buffer (C++ BitWriter)
    TPjgReader      abstract byte source                  (C++ Reader)
      TPjgMemoryReader / TPjgStreamReader
    TPjgWriter      abstract byte sink                    (C++ Writer)
      TPjgMemoryWriter / TPjgStreamWriter

  Notes on the translation
    * std::vector<uint8_t> -> TBytes. Buffers grow by doubling and keep a
      separate FCount, so Length(FData) is capacity, not size. Always use
      the NumBytesWritten/GetData methods, never Length() directly.
    * The C++ FileReader/FileWriter/StreamReader/StreamWriter classes all
      collapse into TPjgStreamReader/TPjgStreamWriter: pass a TFileStream
      for files, a TMemoryStream for memory, any TStream otherwise.
    * The C++ code throws std::runtime_error in a couple of places; here
      that is EPackJPG.
 ==============================================================================}
unit PackJPG.BitOps;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}

interface

uses
  {$IFDEF FPC}SysUtils, Classes{$ELSE}System.SysUtils, System.Classes{$ENDIF};

type
  { Base exception for the whole packJPG port. }
  EPackJPG = class(Exception);

{==============================================================================
  Helper routines - the C++ macros from bitops.h
 ==============================================================================}

// RBITS( c, n ): the n rightmost (lowest) bits of a byte.
function RBits(C: Byte; N: Integer): Byte; inline;
// LBITS( c, n ): the n leftmost (highest) bits of a byte.
function LBits(C: Byte; N: Integer): Byte; inline;
// MBITS( c, l, r ): bits l..r out of a byte.
function MBits(C: Byte; L, R: Integer): Byte; inline;
// BITN( c, n ): bit n of a byte.
function BitN(C: Byte; N: Integer): Byte; inline;
// BITLEN( l, v ): number of bits needed to hold v.
function BitLen(V: Cardinal): Integer; inline;
// FDIV2( v, p ): arithmetic shift right that rounds towards zero.
function FDiv2(V, P: Integer): Integer; inline;
// 32 bit versions used by TPjgBitWriter.
function RBits32(Val: Cardinal; N: Integer): Cardinal; inline;
function MBits32(Val: Cardinal; L, R: Integer): Cardinal; inline;

{==============================================================================
  TPjgBitReader - reads a memory block bit by bit (MSB first)

  The reader does NOT own or copy the data: the caller must keep the buffer
  alive for the lifetime of the reader (same contract as the C++ class).
  Reading past the end is not an error - Eof becomes True and the number of
  bits requested beyond the end is accumulated in Peof.
 ==============================================================================}
type
  TPjgBitReader = class
  private
    FData: PByte;
    FLByte: Integer;   // total size in bytes
    FCByte: Integer;   // current byte position
    FCBit: Integer;    // bits still unread in the current byte (8..1)
    FPeof: Integer;    // number of bits requested past the end
    FEof: Boolean;
    procedure UpdateCurrByte; inline;
  public
    constructor Create(AData: PByte; ASize: Integer);

    // Reads NBits bits, MSB first. Returns 0 once Eof is set.
    function Read(NBits: Integer): Cardinal;
    // Reads a single bit.
    function ReadBit: Byte;
    // Skips the padding bits of the current byte, returning the first
    // padding bit found (or FillBit if the reader is already byte aligned).
    function Unpad(FillBit: Byte): Byte;

    procedure SetPos(ABytePos, ABitPos: Integer);
    procedure RewindBits(NBits: Integer);

    property Pos: Integer read FCByte;      // C++ getpos()
    property BitPos: Integer read FCBit;    // C++ getbitp()
    property Eof: Boolean read FEof;
    property Peof: Integer read FPeof;
  end;

{==============================================================================
  TPjgBitWriter - writes bits into a growing byte buffer (MSB first)
 ==============================================================================}
  TPjgBitWriter = class
  private
    FData: TBytes;
    FCount: Integer;    // bytes actually written
    FPadBit: Byte;      // 0 or 1, used to fill the last partial byte
    FCurrByte: Byte;
    FCurrBit: Integer;  // free bits left in FCurrByte (8..1)
    procedure WriteCurrByte; inline;
  public
    // ASizeHint pre-allocates the buffer; 0 lets it grow on demand.
    constructor Create(APadBit: Byte; ASizeHint: Integer = 0);

    // Writes the NumBits lowest bits of Val (NumBits <= 16).
    procedure WriteU16(Val: Word; NumBits: Integer);
    // Writes a single bit (0 or 1).
    procedure WriteBit(Bit: Byte);
    // Fills the rest of the current byte with the pad bit.
    procedure Pad;

    // Pads and returns a right sized copy of everything written.
    function GetBytes: TBytes;
    // Number of *complete* bytes written so far (a partial byte is not counted).
    function NumBytesWritten: Integer;
  end;

{==============================================================================
  TPjgReader / TPjgWriter - byte level streams
 ==============================================================================}
  TPjgReader = class abstract
  public
    // Reads up to Count bytes to Dest, returns the number actually read.
    function Read(Dest: PByte; Count: Integer): Integer; overload; virtual; abstract;
    // Reads up to Count bytes into Dest starting at Offset, growing Dest if
    // needed. Returns the number of bytes read.
    function Read(var Dest: TBytes; Count: Integer; Offset: Integer = 0): Integer; overload; virtual; abstract;
    // Raises EPackJPG when there is nothing left.
    function ReadByte: Byte; virtual; abstract;
    // Returns False when there is nothing left.
    function TryReadByte(out B: Byte): Boolean; virtual; abstract;

    procedure Skip(Count: Integer); virtual; abstract;
    procedure RewindBytes(Count: Integer); virtual; abstract;
    procedure Rewind; virtual; abstract;

    function NumBytesRead: Integer; virtual; abstract;
    function Size: Integer; virtual; abstract;
    function GetData: TBytes; virtual; abstract;
    function HasError: Boolean; virtual; abstract;
    function EndOfReader: Boolean; virtual; abstract;
  end;

  { Reads from a memory block. Two flavours:
      Create(const Bytes)        - takes a reference to the TBytes (no copy)
      Create(Data, Size)         - wraps raw memory the caller owns
    In both cases the underlying memory must outlive the reader. }
  TPjgMemoryReader = class(TPjgReader)
  private
    FRef: TBytes;      // keeps a reference alive when constructed from TBytes
    FData: PByte;
    FSize: Integer;
    FPos: Integer;
  public
    constructor Create(const Bytes: TBytes); overload;
    constructor Create(Data: PByte; ASize: Integer); overload;

    function Read(Dest: PByte; Count: Integer): Integer; overload; override;
    function Read(var Dest: TBytes; Count: Integer; Offset: Integer = 0): Integer; overload; override;
    function ReadByte: Byte; override;
    function TryReadByte(out B: Byte): Boolean; override;

    procedure Skip(Count: Integer); override;
    procedure RewindBytes(Count: Integer); override;
    procedure Rewind; override;

    function NumBytesRead: Integer; override;
    function Size: Integer; override;
    function GetData: TBytes; override;
    function HasError: Boolean; override;
    function EndOfReader: Boolean; override;
  end;

  { Reads a whole TStream into memory up front - this is what the C++
    FileReader and StreamReader both do. Use with TFileStream for files. }
  TPjgStreamReader = class(TPjgMemoryReader)
  public
    constructor Create(AStream: TStream; AOwnsStream: Boolean = False); overload;
  end;

  TPjgWriter = class abstract
  public
    function Write(Src: PByte; Count: Integer): Integer; overload; virtual; abstract;
    function Write(const Bytes: TBytes): Integer; overload; virtual; abstract;
    function WriteByte(B: Byte): Boolean; virtual; abstract;

    function GetData: TBytes; virtual; abstract;
    procedure Reset; virtual; abstract;
    function NumBytesWritten: Integer; virtual; abstract;
    function HasError: Boolean; virtual; abstract;
  end;

  { Collects everything in a growing memory buffer. }
  TPjgMemoryWriter = class(TPjgWriter)
  private
    FData: TBytes;
    FCount: Integer;
    procedure Grow(ANeeded: Integer);
  public
    constructor Create(ASizeHint: Integer = 0);

    function Write(Src: PByte; Count: Integer): Integer; overload; override;
    function Write(const Bytes: TBytes): Integer; overload; override;
    function WriteByte(B: Byte): Boolean; override;

    function GetData: TBytes; override;
    procedure Reset; override;
    function NumBytesWritten: Integer; override;
    function HasError: Boolean; override;

    // Direct access to the internal buffer, valid until the next write.
    // Useful to avoid a copy when handing the result to a caller.
    function DataPtr: PByte;
  end;

  { Writes straight through to a TStream (TFileStream, TMemoryStream, ...). }
  TPjgStreamWriter = class(TPjgWriter)
  private
    FStream: TStream;
    FOwnsStream: Boolean;
    FStart: Int64;
    FError: Boolean;
  public
    constructor Create(AStream: TStream; AOwnsStream: Boolean = False);
    destructor Destroy; override;

    function Write(Src: PByte; Count: Integer): Integer; overload; override;
    function Write(const Bytes: TBytes): Integer; overload; override;
    function WriteByte(B: Byte): Boolean; override;

    function GetData: TBytes; override;
    procedure Reset; override;
    function NumBytesWritten: Integer; override;
    function HasError: Boolean; override;
  end;

implementation

{==============================================================================
  Macro helpers
 ==============================================================================}

function RBits(C: Byte; N: Integer): Byte;
begin
  Result := C and (Byte($FF) shr (8 - N));
end;

function LBits(C: Byte; N: Integer): Byte;
begin
  Result := C shr (8 - N);
end;

function MBits(C: Byte; L, R: Integer): Byte;
begin
  Result := RBits(C, L) shr R;
end;

function BitN(C: Byte; N: Integer): Byte;
begin
  Result := (C shr N) and 1;
end;

function BitLen(V: Cardinal): Integer;
begin
  Result := 0;
  while (V shr Result) > 0 do
    Inc(Result);
end;

function FDiv2(V, P: Integer): Integer;
begin
  if V < 0 then
    Result := -((-V) shr P)
  else
    Result := V shr P;
end;

function RBits32(Val: Cardinal; N: Integer): Cardinal;
begin
  // N = 0 would be a 32 bit shift, which is undefined on x86; handle it here.
  if N <= 0 then
    Result := 0
  else if N >= 32 then
    Result := Val
  else
    Result := Val and (Cardinal($FFFFFFFF) shr (32 - N));
end;

function MBits32(Val: Cardinal; L, R: Integer): Cardinal;
begin
  Result := RBits32(Val, L) shr R;
end;

{==============================================================================
  TPjgBitReader
 ==============================================================================}

constructor TPjgBitReader.Create(AData: PByte; ASize: Integer);
begin
  inherited Create;
  FData := AData;
  FLByte := ASize;
  FCByte := 0;
  FCBit := 8;
  FPeof := 0;
  FEof := ASize <= 0;
end;

procedure TPjgBitReader.UpdateCurrByte;
begin
  Inc(FCByte);
  FEof := FCByte = FLByte;
  FCBit := 8;
end;

function TPjgBitReader.Read(NBits: Integer): Cardinal;
begin
  Result := 0;

  if FEof then
  begin
    Inc(FPeof, NBits);
    Exit(0);
  end;

  while NBits >= FCBit do
  begin
    Dec(NBits, FCBit);
    Result := Result or (Cardinal(RBits(FData[FCByte], FCBit)) shl NBits);
    UpdateCurrByte;
    if FEof then
    begin
      FPeof := NBits;
      Exit(Result);
    end;
  end;

  if NBits > 0 then
  begin
    Result := Result or MBits(FData[FCByte], FCBit, FCBit - NBits);
    Dec(FCBit, NBits);
  end;
end;

function TPjgBitReader.ReadBit: Byte;
begin
  if FEof then
  begin
    Inc(FPeof);
    Exit(0);
  end;

  Dec(FCBit);
  Result := BitN(FData[FCByte], FCBit);
  if FCBit = 0 then
    UpdateCurrByte;
end;

function TPjgBitReader.Unpad(FillBit: Byte): Byte;
begin
  if (FCBit = 8) or FEof then
    Result := FillBit
  else
  begin
    Result := Byte(Read(1));
    while FCBit <> 8 do
      Read(1);
  end;
end;

procedure TPjgBitReader.SetPos(ABytePos, ABitPos: Integer);
begin
  if ABytePos < FLByte then
  begin
    FEof := False;
    FCByte := ABytePos;
    FCBit := ABitPos;
  end
  else
  begin
    FEof := True;
    FCByte := FLByte;
    FCBit := 8;
    FPeof := ((ABytePos - FLByte) * 8) + 8 - ABitPos;
  end;
end;

procedure TPjgBitReader.RewindBits(NBits: Integer);
begin
  if FEof then
  begin
    if NBits > FPeof then
    begin
      Dec(NBits, FPeof);
      FPeof := 0;
    end
    else
    begin
      Dec(FPeof, NBits);
      Exit;
    end;
    FEof := False;
  end;

  Inc(FCBit, NBits);
  Dec(FCByte, FCBit div 8);
  FCBit := FCBit mod 8;
  if FCByte < 0 then
  begin
    FCByte := 0;
    FCBit := 8;
  end;
end;

{==============================================================================
  TPjgBitWriter
 ==============================================================================}

constructor TPjgBitWriter.Create(APadBit: Byte; ASizeHint: Integer);
begin
  inherited Create;
  FPadBit := APadBit;
  FCurrByte := 0;
  FCurrBit := 8;
  FCount := 0;
  if ASizeHint > 0 then
    SetLength(FData, ASizeHint);
end;

procedure TPjgBitWriter.WriteCurrByte;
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
  FData[FCount] := FCurrByte;
  Inc(FCount);
  FCurrByte := 0;
  FCurrBit := 8;
end;

procedure TPjgBitWriter.WriteU16(Val: Word; NumBits: Integer);
begin
  while NumBits >= FCurrBit do
  begin
    FCurrByte := FCurrByte or Byte(MBits32(Val, NumBits, NumBits - FCurrBit));
    Dec(NumBits, FCurrBit);
    WriteCurrByte;
  end;

  if NumBits > 0 then
  begin
    FCurrByte := FCurrByte or Byte(RBits32(Val, NumBits) shl (FCurrBit - NumBits));
    Dec(FCurrBit, NumBits);
  end;
end;

procedure TPjgBitWriter.WriteBit(Bit: Byte);
begin
  Dec(FCurrBit);
  FCurrByte := FCurrByte or Byte(Bit shl FCurrBit);
  if FCurrBit = 0 then
    WriteCurrByte;
end;

procedure TPjgBitWriter.Pad;
begin
  while FCurrBit < 8 do
    WriteBit(FPadBit);
end;

function TPjgBitWriter.GetBytes: TBytes;
begin
  Pad;
  SetLength(Result, FCount);
  if FCount > 0 then
    Move(FData[0], Result[0], FCount);
end;

function TPjgBitWriter.NumBytesWritten: Integer;
begin
  Result := FCount;
end;

{==============================================================================
  TPjgMemoryReader
 ==============================================================================}

constructor TPjgMemoryReader.Create(const Bytes: TBytes);
begin
  inherited Create;
  FRef := Bytes;                      // reference, not a copy
  FSize := Length(FRef);
  if FSize > 0 then
    FData := @FRef[0]
  else
    FData := nil;
  FPos := 0;
end;

constructor TPjgMemoryReader.Create(Data: PByte; ASize: Integer);
begin
  inherited Create;
  FData := Data;
  FSize := ASize;
  if FSize < 0 then
    FSize := 0;
  FPos := 0;
end;

function TPjgMemoryReader.Read(Dest: PByte; Count: Integer): Integer;
begin
  if (Count <= 0) or (Dest = nil) then
    Exit(0);
  Result := FSize - FPos;
  if Result > Count then
    Result := Count;
  if Result > 0 then
  begin
    Move(FData[FPos], Dest^, Result);
    Inc(FPos, Result);
  end
  else
    Result := 0;
end;

function TPjgMemoryReader.Read(var Dest: TBytes; Count: Integer; Offset: Integer): Integer;
var
  Avail: Integer;
begin
  Avail := FSize - FPos;
  if Count < Avail then
    Result := Count
  else
    Result := Avail;
  if Result < 0 then
    Result := 0;

  if Length(Dest) < Result + Offset then
    SetLength(Dest, Result + Offset);

  if Result > 0 then
  begin
    Move(FData[FPos], Dest[Offset], Result);
    Inc(FPos, Result);
  end;
end;

function TPjgMemoryReader.ReadByte: Byte;
begin
  if FPos >= FSize then
    raise EPackJPG.Create('No bytes left to read');
  Result := FData[FPos];
  Inc(FPos);
end;

function TPjgMemoryReader.TryReadByte(out B: Byte): Boolean;
begin
  if FPos >= FSize then
    Exit(False);
  B := FData[FPos];
  Inc(FPos);
  Result := True;
end;

procedure TPjgMemoryReader.Skip(Count: Integer);
begin
  if Count <= 0 then
    Exit;
  if Count > FSize - FPos then
    Count := FSize - FPos;
  Inc(FPos, Count);
end;

procedure TPjgMemoryReader.RewindBytes(Count: Integer);
begin
  if Count <= 0 then
    Exit;
  if Count > FPos then
    Count := FPos;
  Dec(FPos, Count);
end;

procedure TPjgMemoryReader.Rewind;
begin
  FPos := 0;
end;

function TPjgMemoryReader.NumBytesRead: Integer;
begin
  Result := FPos;
end;

function TPjgMemoryReader.Size: Integer;
begin
  Result := FSize;
end;

function TPjgMemoryReader.GetData: TBytes;
begin
  SetLength(Result, FSize);
  if FSize > 0 then
    Move(FData^, Result[0], FSize);
end;

function TPjgMemoryReader.HasError: Boolean;
begin
  Result := False;
end;

function TPjgMemoryReader.EndOfReader: Boolean;
begin
  Result := FPos >= FSize;
end;

{==============================================================================
  TPjgStreamReader
 ==============================================================================}

constructor TPjgStreamReader.Create(AStream: TStream; AOwnsStream: Boolean);
var
  Buf: TBytes;
  Len: Int64;
begin
  if AStream = nil then
    raise EPackJPG.Create('TPjgStreamReader: stream is nil');
  try
    Len := AStream.Size - AStream.Position;
    if Len < 0 then
      Len := 0;
    if Len > MaxInt then
      raise EPackJPG.Create('TPjgStreamReader: stream larger than 2 GB');
    SetLength(Buf, Integer(Len));
    if Len > 0 then
      AStream.ReadBuffer(Buf[0], Integer(Len));
  finally
    if AOwnsStream then
      AStream.Free;
  end;
  inherited Create(Buf);
end;

{==============================================================================
  TPjgMemoryWriter
 ==============================================================================}

constructor TPjgMemoryWriter.Create(ASizeHint: Integer);
begin
  inherited Create;
  FCount := 0;
  if ASizeHint > 0 then
    SetLength(FData, ASizeHint);
end;

procedure TPjgMemoryWriter.Grow(ANeeded: Integer);
var
  Cap: Integer;
begin
  Cap := Length(FData);
  if FCount + ANeeded <= Cap then
    Exit;
  if Cap < 1024 then
    Cap := 1024;
  while Cap < FCount + ANeeded do
    Cap := Cap * 2;
  SetLength(FData, Cap);
end;

function TPjgMemoryWriter.Write(Src: PByte; Count: Integer): Integer;
begin
  if (Count <= 0) or (Src = nil) then
    Exit(0);
  Grow(Count);
  Move(Src^, FData[FCount], Count);
  Inc(FCount, Count);
  Result := Count;
end;

function TPjgMemoryWriter.Write(const Bytes: TBytes): Integer;
begin
  if Length(Bytes) = 0 then
    Exit(0);
  Result := Write(@Bytes[0], Length(Bytes));
end;

function TPjgMemoryWriter.WriteByte(B: Byte): Boolean;
begin
  Grow(1);
  FData[FCount] := B;
  Inc(FCount);
  Result := True;
end;

function TPjgMemoryWriter.GetData: TBytes;
begin
  SetLength(Result, FCount);
  if FCount > 0 then
    Move(FData[0], Result[0], FCount);
end;

function TPjgMemoryWriter.DataPtr: PByte;
begin
  if FCount > 0 then
    Result := @FData[0]
  else
    Result := nil;
end;

procedure TPjgMemoryWriter.Reset;
begin
  FCount := 0;
end;

function TPjgMemoryWriter.NumBytesWritten: Integer;
begin
  Result := FCount;
end;

function TPjgMemoryWriter.HasError: Boolean;
begin
  Result := False;
end;

{==============================================================================
  TPjgStreamWriter
 ==============================================================================}

constructor TPjgStreamWriter.Create(AStream: TStream; AOwnsStream: Boolean);
begin
  inherited Create;
  if AStream = nil then
    raise EPackJPG.Create('TPjgStreamWriter: stream is nil');
  FStream := AStream;
  FOwnsStream := AOwnsStream;
  FStart := AStream.Position;
  FError := False;
end;

destructor TPjgStreamWriter.Destroy;
begin
  if FOwnsStream then
    FStream.Free;
  inherited Destroy;
end;

function TPjgStreamWriter.Write(Src: PByte; Count: Integer): Integer;
begin
  if (Count <= 0) or (Src = nil) then
    Exit(0);
  try
    Result := FStream.Write(Src^, Count);
    if Result <> Count then
      FError := True;
  except
    FError := True;
    Result := 0;
  end;
end;

function TPjgStreamWriter.Write(const Bytes: TBytes): Integer;
begin
  if Length(Bytes) = 0 then
    Exit(0);
  Result := Write(@Bytes[0], Length(Bytes));
end;

function TPjgStreamWriter.WriteByte(B: Byte): Boolean;
begin
  Result := Write(@B, 1) = 1;
end;

function TPjgStreamWriter.GetData: TBytes;
var
  Saved: Int64;
  Len: Int64;
begin
  Saved := FStream.Position;
  try
    Len := FStream.Size - FStart;
    if Len < 0 then
      Len := 0;
    SetLength(Result, Integer(Len));
    if Len > 0 then
    begin
      FStream.Position := FStart;
      FStream.ReadBuffer(Result[0], Integer(Len));
    end;
  finally
    FStream.Position := Saved;
  end;
end;

procedure TPjgStreamWriter.Reset;
begin
  FStream.Position := FStart;
  FStream.Size := FStart;
  FError := False;
end;

function TPjgStreamWriter.NumBytesWritten: Integer;
begin
  Result := Integer(FStream.Size - FStart);
end;

function TPjgStreamWriter.HasError: Boolean;
begin
  Result := FError;
end;

end.
