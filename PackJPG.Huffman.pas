{==============================================================================
  PackJPG.Huffman  -  Delphi port of packjpg.cpp, part 2 of 5

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 6641-7365: the JPEG entropy layer.

    jpg_build_huffcodes    -> BuildHuffCodes
    jpg_next_huffcode      -> NextHuffCode
    jpg_decode_block_seq   -> DecodeBlockSeq       (baseline sequential)
    jpg_encode_block_seq   -> EncodeBlockSeq
    jpg_decode_dc_prg_fs   -> DecodeDcPrgFs        (progressive, first scan)
    jpg_encode_dc_prg_fs   -> EncodeDcPrgFs
    jpg_decode_ac_prg_fs   -> DecodeAcPrgFs
    jpg_encode_ac_prg_fs   -> EncodeAcPrgFs
    jpg_decode_dc_prg_sa   -> DecodeDcPrgSa        (successive approximation)
    jpg_encode_dc_prg_sa   -> EncodeDcPrgSa
    jpg_decode_ac_prg_sa   -> DecodeAcPrgSa
    jpg_encode_ac_prg_sa   -> EncodeAcPrgSa
    jpg_decode_eobrun_sa   -> DecodeEobrunSa
    jpg_encode_eobrun      -> EncodeEobrun
    jpg_encode_crbits      -> EncodeCrBits
    jpg_next_mcupos        -> NextMcuPos           (interleaved)
    jpg_next_mcuposn       -> NextMcuPosN          (non interleaved)
    jpg_skip_eobrun        -> SkipEobrun

  Translation notes
    * The C++ passes int* for in/out counters (eobrun, dpos, rstw, ...). Those
      become plain var parameters - same semantics, no pointer arithmetic.
    * std::vector<uint8_t> storw, the correction-bit spool, becomes TBitStore:
      a record with a growing TBytes and an explicit count, so Clear does not
      free the buffer and the spool never reallocates in the hot path.
    * The functions that need image geometry take the TPjgState; the rest are
      free functions, exactly as in the original.
    * Return values are unchanged, including the negative error codes and the
      status codes 0/1/2 from the MCU steppers. -1 means a corrupt bitstream,
      1 means a restart marker is due, 2 means the scan is finished.
 ==============================================================================}
unit PackJPG.Huffman;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.State;

type
  { The C++ std::vector<uint8_t> storw. Holds pending successive-approximation
    correction bits until they can be flushed after the next Huffman code. }
  TBitStore = record
    Data: TBytes;
    Count: Integer;
    procedure Add(B: Byte);
    procedure Clear;
  end;

{ Builds huffman codes and the matching decode tree from DHT data.
  CLen is the 16 byte length table, CVal the symbol table. }
procedure BuildHuffCodes(CLen, CVal: PByte; HC: PHuffCodes; HT: PHuffTree);

{ Returns the next code from the huffman tree, or a negative value on error. }
function NextHuffCode(HuffR: TPjgBitReader; CTree: PHuffTree): Integer;

// --- sequential ---
function DecodeBlockSeq(HuffR: TPjgBitReader; DCTree, ACTree: PHuffTree;
  Block: PSmallIntArray): Integer;
function EncodeBlockSeq(HuffW: TPjgBitWriter; DCTbl, ACTbl: PHuffCodes;
  Block: PSmallIntArray): Integer;

// --- progressive, first scan ---
function DecodeDcPrgFs(HuffR: TPjgBitReader; DCTree: PHuffTree;
  Block: PSmallIntArray): Integer;
function EncodeDcPrgFs(HuffW: TPjgBitWriter; DCTbl: PHuffCodes;
  Block: PSmallIntArray): Integer;
function DecodeAcPrgFs(HuffR: TPjgBitReader; ACTree: PHuffTree;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;
function EncodeAcPrgFs(HuffW: TPjgBitWriter; ACTbl: PHuffCodes;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;

// --- progressive, successive approximation ---
function DecodeDcPrgSa(HuffR: TPjgBitReader; Block: PSmallIntArray): Integer;
function EncodeDcPrgSa(HuffW: TPjgBitWriter; Block: PSmallIntArray): Integer;
function DecodeAcPrgSa(HuffR: TPjgBitReader; ACTree: PHuffTree;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;
function EncodeAcPrgSa(HuffW: TPjgBitWriter; var Storw: TBitStore;
  ACTbl: PHuffCodes; Block: PSmallIntArray; var Eobrun: Integer;
  From, Upto: Integer): Integer;
function DecodeEobrunSa(HuffR: TPjgBitReader; Block: PSmallIntArray;
  var Eobrun: Integer; From, Upto: Integer): Integer;

// --- shared ---
function EncodeEobrun(HuffW: TPjgBitWriter; ACTbl: PHuffCodes;
  var Eobrun: Integer): Integer;
function EncodeCrBits(HuffW: TPjgBitWriter; var Storw: TBitStore): Integer;

// --- MCU stepping ---
function NextMcuPos(S: TPjgState; var Mcu, Cmp, Csc, Sub, Dpos, Rstw: Integer): Integer;
function NextMcuPosN(S: TPjgState; var Cmp, Dpos, Rstw: Integer): Integer;
function SkipEobrun(S: TPjgState; var Cmp, Dpos, Rstw, Eobrun: Integer): Integer;

implementation

uses
  PackJPG.Tables;

{==============================================================================
  TBitStore
 ==============================================================================}

procedure TBitStore.Add(B: Byte);
var
  Cap: Integer;
begin
  Cap := Length(Data);
  if Count >= Cap then
  begin
    if Cap < 256 then
      Cap := 256
    else
      Cap := Cap * 2;
    SetLength(Data, Cap);
  end;
  Data[Count] := B;
  Inc(Count);
end;

procedure TBitStore.Clear;
begin
  // Keeps the buffer, drops the contents - the C++ storw.clear() does the same.
  Count := 0;
end;

{==============================================================================
  Huffman table construction
 ==============================================================================}

procedure BuildHuffCodes(CLen, CVal: PByte; HC: PHuffCodes; HT: PHuffTree);
var
  NextFree, Code, Node: Integer;
  I, J, K: Integer;
begin
  // Fill with zeroes.
  FillChar(HC^.CLen, SizeOf(HC^.CLen), 0);
  FillChar(HC^.CVal, SizeOf(HC^.CVal), 0);
  FillChar(HT^.L, SizeOf(HT^.L), 0);
  FillChar(HT^.R, SizeOf(HT^.R), 0);

  // --- 1st part: build the huffman codes ---
  // The symbol value of a code is its position in the table.
  K := 0;
  Code := 0;
  for I := 0 to 15 do
  begin
    for J := 0 to Integer(CLen[I]) - 1 do
    begin
      HC^.CLen[CVal[K]] := Word(1 + I);
      HC^.CVal[CVal[K]] := Word(Code);
      Inc(K);
      Inc(Code);
    end;
    Code := Code shl 1;
  end;

  // Find the maximum eobrun value.
  HC^.MaxEobrun := 0;
  for I := 14 downto 0 do
    if HC^.CLen[I shl 4] > 0 then
    begin
      HC^.MaxEobrun := Word((2 shl I) - 1);
      Break;
    end;

  // --- 2nd part: use the codes to build the decoding tree ---
  NextFree := 1;

  // Work through every code, creating links between the nodes.
  for I := 0 to 255 do
  begin
    Node := 0;
    // Walk the code and store the path.
    for J := HC^.CLen[I] - 1 downto 1 do
    begin
      if ((HC^.CVal[I] shr J) and 1) = 1 then
      begin
        if HT^.R[Node] = 0 then
        begin
          HT^.R[Node] := Word(NextFree);
          Inc(NextFree);
        end;
        Node := HT^.R[Node];
      end
      else
      begin
        if HT^.L[Node] = 0 then
        begin
          HT^.L[Node] := Word(NextFree);
          Inc(NextFree);
        end;
        Node := HT^.L[Node];
      end;
    end;
    // The last link is the target value plus 256.
    if HC^.CLen[I] > 0 then
    begin
      if (HC^.CVal[I] and 1) = 1 then
        HT^.R[Node] := Word(I + 256)
      else
        HT^.L[Node] := Word(I + 256);
    end;
  end;
end;

function NextHuffCode(HuffR: TPjgBitReader; CTree: PHuffTree): Integer;
var
  Node: Integer;
begin
  Node := 0;
  while Node < 256 do
  begin
    if HuffR.Read(1) = 1 then
      Node := CTree^.R[Node]
    else
      Node := CTree^.L[Node];
    if Node = 0 then
      Break;
  end;
  Result := Node - 256;
end;

{==============================================================================
  Sequential block coding
 ==============================================================================}

function DecodeBlockSeq(HuffR: TPjgBitReader; DCTree, ACTree: PHuffTree;
  Block: PSmallIntArray): Integer;
var
  N: Word;
  S, Z: Byte;
  Eob, BPos, HC: Integer;
begin
  Eob := 64;

  // Decode DC.
  HC := NextHuffCode(HuffR, DCTree);
  if HC < 0 then
    Exit(-1);
  S := Byte(HC);
  N := Word(HuffR.Read(S));
  Block[0] := SmallInt(DEVLI(S, N));

  // Decode AC.
  BPos := 1;
  while BPos < 64 do
  begin
    HC := NextHuffCode(HuffR, ACTree);
    if HC > 0 then
    begin
      Z := LBits(Byte(HC), 4);
      S := RBits(Byte(HC), 4);
      N := Word(HuffR.Read(S));
      if (Integer(Z) + BPos) >= 64 then
        Exit(-1); // run is too long
      while Z > 0 do
      begin
        Block[BPos] := 0;
        Inc(BPos);
        Dec(Z);
      end;
      Block[BPos] := SmallInt(DEVLI(S, N));
      Inc(BPos);
    end
    else if HC = 0 then
    begin
      // EOB - the remaining coefficients are already zero.
      Eob := BPos;
      Break;
    end
    else
      Exit(-1);
  end;

  Result := Eob;
end;

function EncodeBlockSeq(HuffW: TPjgBitWriter; DCTbl, ACTbl: PHuffCodes;
  Block: PSmallIntArray): Integer;
var
  N: Word;
  S, Z: Byte;
  BPos, HC: Integer;
begin
  // Encode DC.
  S := Byte(PBITLEN_N2048_2047[Block[0]]);
  N := Word(ENVLI(S, Block[0]));
  HuffW.WriteU16(DCTbl^.CVal[S], DCTbl^.CLen[S]);
  HuffW.WriteU16(N, S);

  // Encode AC.
  Z := 0;
  for BPos := 1 to 63 do
  begin
    if Block[BPos] <> 0 then
    begin
      // Write any pending runs of sixteen zeroes.
      while Z >= 16 do
      begin
        HuffW.WriteU16(ACTbl^.CVal[$F0], ACTbl^.CLen[$F0]);
        Dec(Z, 16);
      end;
      // VLI encode.
      S := Byte(PBITLEN_N2048_2047[Block[BPos]]);
      N := Word(ENVLI(S, Block[BPos]));
      HC := (Integer(Z) shl 4) + S;
      HuffW.WriteU16(ACTbl^.CVal[HC], ACTbl^.CLen[HC]);
      HuffW.WriteU16(N, S);
      Z := 0;
    end
    else
      Inc(Z);
  end;

  // Write EOB if needed.
  if Z > 0 then
    HuffW.WriteU16(ACTbl^.CVal[$00], ACTbl^.CLen[$00]);

  Result := 64 - Integer(Z);
end;

{==============================================================================
  Progressive coding - first scan
 ==============================================================================}

function DecodeDcPrgFs(HuffR: TPjgBitReader; DCTree: PHuffTree;
  Block: PSmallIntArray): Integer;
var
  N: Word;
  S: Byte;
  HC: Integer;
begin
  HC := NextHuffCode(HuffR, DCTree);
  if HC < 0 then
    Exit(-1);
  S := Byte(HC);
  N := Word(HuffR.Read(S));
  Block[0] := SmallInt(DEVLI(S, N));
  Result := 0;
end;

function EncodeDcPrgFs(HuffW: TPjgBitWriter; DCTbl: PHuffCodes;
  Block: PSmallIntArray): Integer;
var
  N: Word;
  S: Byte;
begin
  S := Byte(PBITLEN_N2048_2047[Block[0]]);
  N := Word(ENVLI(S, Block[0]));
  HuffW.WriteU16(DCTbl^.CVal[S], DCTbl^.CLen[S]);
  HuffW.WriteU16(N, S);
  Result := 0;
end;

function DecodeAcPrgFs(HuffR: TPjgBitReader; ACTree: PHuffTree;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;
var
  N: Word;
  S, Z: Byte;
  Eob, BPos, HC, L, R: Integer;
begin
  Eob := Upto + 1;
  BPos := From;
  while BPos <= Upto do
  begin
    HC := NextHuffCode(HuffR, ACTree);
    if HC < 0 then
      Exit(-1);
    L := LBits(Byte(HC), 4);
    R := RBits(Byte(HC), 4);
    if (L = 15) or (R > 0) then
    begin
      // Decode run/level combination.
      Z := Byte(L);
      S := Byte(R);
      N := Word(HuffR.Read(S));
      if (Integer(Z) + BPos) > Upto then
        Exit(-1); // run is too long
      while Z > 0 do
      begin
        Block[BPos] := 0;
        Inc(BPos);
        Dec(Z);
      end;
      Block[BPos] := SmallInt(DEVLI(S, N));
      Inc(BPos);
    end
    else
    begin
      // Decode eobrun.
      Eob := BPos;
      S := Byte(L);
      N := Word(HuffR.Read(S));
      Eobrun := E_DEVLI(S, N);
      Break;
    end;
  end;
  Result := Eob;
end;

function EncodeAcPrgFs(HuffW: TPjgBitWriter; ACTbl: PHuffCodes;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;
var
  N: Word;
  S, Z: Byte;
  BPos, HC: Integer;
begin
  Z := 0;
  for BPos := From to Upto do
  begin
    if Block[BPos] <> 0 then
    begin
      EncodeEobrun(HuffW, ACTbl, Eobrun);
      while Z >= 16 do
      begin
        HuffW.WriteU16(ACTbl^.CVal[$F0], ACTbl^.CLen[$F0]);
        Dec(Z, 16);
      end;
      S := Byte(PBITLEN_N2048_2047[Block[BPos]]);
      N := Word(ENVLI(S, Block[BPos]));
      HC := (Integer(Z) shl 4) + S;
      HuffW.WriteU16(ACTbl^.CVal[HC], ACTbl^.CLen[HC]);
      HuffW.WriteU16(N, S);
      Z := 0;
    end
    else
      Inc(Z);
  end;

  // Check eob, increment eobrun if needed.
  if Z > 0 then
  begin
    Inc(Eobrun);
    if Eobrun = ACTbl^.MaxEobrun then
      EncodeEobrun(HuffW, ACTbl, Eobrun);
    Result := 1 + Upto - Integer(Z);
  end
  else
    Result := 1 + Upto;
end;

{==============================================================================
  Progressive coding - successive approximation
 ==============================================================================}

function DecodeDcPrgSa(HuffR: TPjgBitReader; Block: PSmallIntArray): Integer;
begin
  // Decode the next bit of the dc coefficient.
  Block[0] := SmallInt(HuffR.Read(1));
  Result := 0;
end;

function EncodeDcPrgSa(HuffW: TPjgBitWriter; Block: PSmallIntArray): Integer;
begin
  // Encode the next bit of the dc coefficient.
  HuffW.WriteU16(Word(Block[0]), 1);
  Result := 0;
end;

function DecodeAcPrgSa(HuffR: TPjgBitReader; ACTree: PHuffTree;
  Block: PSmallIntArray; var Eobrun: Integer; From, Upto: Integer): Integer;
var
  N: Word;
  S: Byte;
  Z, V: ShortInt;
  BPos, Eob, HC, L, R: Integer;
begin
  BPos := From;
  Eob := Upto;

  // Decode AC successive approximation bits.
  if Eobrun = 0 then
    while BPos <= Upto do
    begin
      HC := NextHuffCode(HuffR, ACTree);
      if HC < 0 then
        Exit(-1);
      L := LBits(Byte(HC), 4);
      R := RBits(Byte(HC), 4);
      if (L = 15) or (R > 0) then
      begin
        // Decode run/level combination.
        Z := ShortInt(L);
        S := Byte(R);
        if S = 0 then
          V := 0
        else if S = 1 then
        begin
          N := Word(HuffR.Read(1));
          if N = 0 then V := -1 else V := 1; // fast decode vli
        end
        else
          Exit(-1); // decoding error

        // Write zeroes / write correction bits.
        while True do
        begin
          if Block[BPos] = 0 then
          begin
            // Skip zeroes / write value.
            if Z > 0 then
              Dec(Z)
            else
            begin
              Block[BPos] := V;
              Inc(BPos);
              Break;
            end;
          end
          else
          begin
            // Read correction bit.
            N := Word(HuffR.Read(1));
            if Block[BPos] > 0 then
              Block[BPos] := SmallInt(N)
            else
              Block[BPos] := SmallInt(-Integer(N));
          end;
          // C++: if ( bpos++ >= to ) return -1;  (the increment after the
          // comparison is unobservable on the error path)
          if BPos >= Upto then
            Exit(-1);
          Inc(BPos);
        end;
      end
      else
      begin
        // Decode eobrun.
        Eob := BPos;
        S := Byte(L);
        N := Word(HuffR.Read(S));
        Eobrun := E_DEVLI(S, N);
        Break;
      end;
    end;

  // Read after-eob correction bits.
  if Eobrun > 0 then
  begin
    while BPos <= Upto do
    begin
      if Block[BPos] <> 0 then
      begin
        N := Word(HuffR.Read(1));
        if Block[BPos] > 0 then
          Block[BPos] := SmallInt(N)
        else
          Block[BPos] := SmallInt(-Integer(N));
      end;
      Inc(BPos);
    end;
  end;

  Result := Eob;
end;

function EncodeAcPrgSa(HuffW: TPjgBitWriter; var Storw: TBitStore;
  ACTbl: PHuffCodes; Block: PSmallIntArray; var Eobrun: Integer;
  From, Upto: Integer): Integer;
var
  N: Word;
  S, Z: Byte;
  Eob, BPos, HC: Integer;
begin
  Eob := From;

  // Check if the block contains any newly nonzero coefficients and find the
  // position of eob.
  for BPos := Upto downto From do
    if (Block[BPos] = 1) or (Block[BPos] = -1) then
    begin
      Eob := BPos + 1;
      Break;
    end;

  // Encode eobrun if needed.
  if (Eob > From) and (Eobrun > 0) then
  begin
    EncodeEobrun(HuffW, ACTbl, Eobrun);
    EncodeCrBits(HuffW, Storw);
  end;

  // Encode AC.
  Z := 0;
  BPos := From;
  while BPos < Eob do
  begin
    if Block[BPos] = 0 then
    begin
      Inc(Z);
      if Z = 16 then
      begin
        HuffW.WriteU16(ACTbl^.CVal[$F0], ACTbl^.CLen[$F0]);
        EncodeCrBits(HuffW, Storw);
        Z := 0;
      end;
    end
    else if (Block[BPos] = 1) or (Block[BPos] = -1) then
    begin
      // VLI encode.
      S := Byte(PBITLEN_N2048_2047[Block[BPos]]);
      N := Word(ENVLI(S, Block[BPos]));
      HC := (Integer(Z) shl 4) + S;
      HuffW.WriteU16(ACTbl^.CVal[HC], ACTbl^.CLen[HC]);
      HuffW.WriteU16(N, S);
      // Write correction bits.
      EncodeCrBits(HuffW, Storw);
      Z := 0;
    end
    else
    begin
      // Store correction bits.
      N := Word(Block[BPos] and $1);
      Storw.Add(Byte(N));
    end;
    Inc(BPos);
  end;

  // Fast processing after eob.
  while BPos <= Upto do
  begin
    if Block[BPos] <> 0 then
    begin
      N := Word(Block[BPos] and $1);
      Storw.Add(Byte(N));
    end;
    Inc(BPos);
  end;

  // Check eob, increment eobrun if needed.
  if Eob <= Upto then
  begin
    Inc(Eobrun);
    if Eobrun = ACTbl^.MaxEobrun then
    begin
      EncodeEobrun(HuffW, ACTbl, Eobrun);
      EncodeCrBits(HuffW, Storw);
    end;
  end;

  Result := Eob;
end;

function DecodeEobrunSa(HuffR: TPjgBitReader; Block: PSmallIntArray;
  var Eobrun: Integer; From, Upto: Integer): Integer;
var
  N: Word;
  BPos: Integer;
begin
  // Fast eobrun decoding routine for successive approximation.
  // Eobrun is unused here; the parameter is kept to match the original.
  for BPos := From to Upto do
    if Block[BPos] <> 0 then
    begin
      N := Word(HuffR.Read(1));
      if Block[BPos] > 0 then
        Block[BPos] := SmallInt(N)
      else
        Block[BPos] := SmallInt(-Integer(N));
    end;
  Result := 0;
end;

{==============================================================================
  Shared helpers
 ==============================================================================}

function EncodeEobrun(HuffW: TPjgBitWriter; ACTbl: PHuffCodes;
  var Eobrun: Integer): Integer;
var
  N: Word;
  S: Integer;
  HC: Integer;
begin
  if Eobrun > 0 then
  begin
    while Eobrun > ACTbl^.MaxEobrun do
    begin
      HuffW.WriteU16(ACTbl^.CVal[$E0], ACTbl^.CLen[$E0]);
      HuffW.WriteU16(Word(E_ENVLI(14, 32767)), 14);
      Dec(Eobrun, ACTbl^.MaxEobrun);
    end;
    // C++ BITLEN( s, *eobrun ) followed by s--
    S := BitLen(Cardinal(Eobrun));
    Dec(S);
    N := Word(E_ENVLI(S, Eobrun));
    HC := S shl 4;
    HuffW.WriteU16(ACTbl^.CVal[HC], ACTbl^.CLen[HC]);
    HuffW.WriteU16(N, S);
    Eobrun := 0;
  end;
  Result := 0;
end;

function EncodeCrBits(HuffW: TPjgBitWriter; var Storw: TBitStore): Integer;
var
  I: Integer;
begin
  for I := 0 to Storw.Count - 1 do
    HuffW.WriteBit(Storw.Data[I]);
  Storw.Clear;
  Result := 0;
end;

{==============================================================================
  MCU stepping
 ==============================================================================}

function NextMcuPos(S: TPjgState; var Mcu, Cmp, Csc, Sub, Dpos, Rstw: Integer): Integer;
var
  Sta: Integer;
begin
  Sta := 0;

  // Increment all counts where needed.
  Inc(Sub);
  if Sub >= S.CmpNfo[Cmp].MBS then
  begin
    Sub := 0;
    Inc(Csc);
    if Csc >= S.CsCmpC then
    begin
      Csc := 0;
      Cmp := S.CsCmp[0];
      Inc(Mcu);
      if Mcu >= S.McuC then
        Sta := 2
      else if S.RstI > 0 then
      begin
        Dec(Rstw);
        if Rstw = 0 then
          Sta := 1;
      end;
    end
    else
      Cmp := S.CsCmp[Csc];
  end;

  // Get the correct position in the image (x and y).
  if S.CmpNfo[Cmp].SFH > 1 then
  begin
    // Fix mcu order.
    Dpos := (Mcu div S.McuH) * S.CmpNfo[Cmp].SFH + (Sub div S.CmpNfo[Cmp].SFV);
    Dpos := Dpos * S.CmpNfo[Cmp].BCH;
    Dpos := Dpos + (Mcu mod S.McuH) * S.CmpNfo[Cmp].SFV + (Sub mod S.CmpNfo[Cmp].SFV);
  end
  else if S.CmpNfo[Cmp].SFV > 1 then
    // Simple calculation, enough when simple fixing suffices.
    Dpos := (Mcu * S.CmpNfo[Cmp].MBS) + Sub
  else
    // No calculation needed without subsampling.
    Dpos := Mcu;

  Result := Sta;
end;

function NextMcuPosN(S: TPjgState; var Cmp, Dpos, Rstw: Integer): Integer;
begin
  Inc(Dpos);

  // Fix for non interleaved mcu - horizontal.
  if S.CmpNfo[Cmp].BCH <> S.CmpNfo[Cmp].NCH then
    if (Dpos mod S.CmpNfo[Cmp].BCH) = S.CmpNfo[Cmp].NCH then
      Dpos := Dpos + (S.CmpNfo[Cmp].BCH - S.CmpNfo[Cmp].NCH);

  // Fix for non interleaved mcu - vertical.
  if S.CmpNfo[Cmp].BCV <> S.CmpNfo[Cmp].NCV then
    if (Dpos div S.CmpNfo[Cmp].BCH) = S.CmpNfo[Cmp].NCV then
      Dpos := S.CmpNfo[Cmp].BC;

  // Check position.
  if Dpos >= S.CmpNfo[Cmp].BC then
    Exit(2)
  else if S.RstI > 0 then
  begin
    Dec(Rstw);
    if Rstw = 0 then
      Exit(1);
  end;

  Result := 0;
end;

function SkipEobrun(S: TPjgState; var Cmp, Dpos, Rstw, Eobrun: Integer): Integer;
begin
  if Eobrun > 0 then
  begin
    // Compare the rst wait counter if needed.
    if S.RstI > 0 then
    begin
      if Eobrun > Rstw then
        Exit(-1)
      else
        Dec(Rstw, Eobrun);
    end;

    // Fix for non interleaved mcu - horizontal.
    if S.CmpNfo[Cmp].BCH <> S.CmpNfo[Cmp].NCH then
      Dpos := Dpos + (((Dpos mod S.CmpNfo[Cmp].BCH) + Eobrun) div S.CmpNfo[Cmp].NCH) *
        (S.CmpNfo[Cmp].BCH - S.CmpNfo[Cmp].NCH);

    // Fix for non interleaved mcu - vertical.
    if S.CmpNfo[Cmp].BCV <> S.CmpNfo[Cmp].NCV then
      if (Dpos div S.CmpNfo[Cmp].BCH) >= S.CmpNfo[Cmp].NCV then
        Dpos := Dpos + (S.CmpNfo[Cmp].BCV - S.CmpNfo[Cmp].NCV) * S.CmpNfo[Cmp].BCH;

    // Skip blocks.
    Dpos := Dpos + Eobrun;

    // Reset eobrun.
    Eobrun := 0;

    // Check position.
    if Dpos = S.CmpNfo[Cmp].BC then
      Exit(2)
    else if Dpos > S.CmpNfo[Cmp].BC then
      Exit(-1)
    else if S.RstI > 0 then
      if Rstw = 0 then
        Exit(1);
  end;

  Result := 0;
end;

end.
