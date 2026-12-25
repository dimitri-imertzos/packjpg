{==============================================================================
  PackJPG.Predict  -  Delphi port of packjpg.cpp, part 4 of 5

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  The prediction and context-modelling layer that the PJG models sit on top of:

    adapt_icos             -> AdaptIcos
    predict_dc             -> PredictDc
    unpredict_dc           -> UnpredictDc
    check_value_range      -> CheckValueRange
    calc_zdst_lists        -> CalcZdstLists
    pjg_get_zerosort_scan  -> GetZerosortScan
    pjg_optimize_header    -> OptimizeHeader
    pjg_unoptimize_header  -> UnoptimizeHeader
    pjg_aavrg_prepare      -> AavrgPrepare
    pjg_aavrg_context      -> AavrgContext
    pjg_lakh_context       -> LakhContext
    get_context_nnb        -> GetContextNnb
    idct_2d_fst_8x1/1x8    -> Idct2dFst8x1 / Idct2dFst1x8
    dc_1ddct_predictor     -> Dc1dDctPredictor

  Not ported
    * idct_2d_fst_8x8 sits behind #if !defined(BUILD_LIB) && defined(DEV_BUILD)
      and its only caller is dump_pgm. It is not reachable from a library
      build, which is why PackJPG.DCT does not carry its coefficient order.
    * dc_coll_predictor / plocoi are behind #if defined(USE_PLOCOI), which the
      original leaves commented out. The 1D DCT predictor is the live path.
    * par_pre_pack: predict_dc and calc_zdst_lists farm their per-component
      loops out to worker threads. Each component only touches its own arrays,
      so running them in sequence produces identical output.

  Pointer arithmetic
    The C++ builds context pointers that deliberately point BEFORE their
    buffer - abs_store + (-2 - 2*w) for the top-top neighbour, for instance.
    The guards on p_x / p_y mean every actual dereference lands back inside
    the array, but forming those pointers is undefined behaviour in C++ and
    would be just as fragile here. This port keeps the offsets as integers and
    indexes the base array instead: identical arithmetic on every access that
    really happens, with no invalid pointer ever constructed.
 ==============================================================================}
unit PackJPG.Predict;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.State;

type
  PWordArray = ^TWordArray;
  TWordArray = array[0..0] of Word;

  { Replaces the C++ unsigned short* abs_coeffs[6] quick-access array. Offs
    holds what the C++ folds into the pointers; see the header note. }
  TAavrgCtx = record
    Store: PWordArray;              // base of the absolute-value storage
    Offs: array[0..5] of Integer;   // offsets of the six neighbour positions
    Weights: array[0..5] of Integer;
  end;

  { Prediction coefficient pointers for the Lakhani context. }
  TCoeffPtrs = array[0..7] of PSmallIntArray;
  TPredCf = array[0..7] of Integer;

// --- IDCT tables and coefficient transforms ---
function AdaptIcos(S: TPjgState): Boolean;
function Idct2dFst8x1(S: TPjgState; Cmp, Dpos, IX: Integer): Integer;
function Idct2dFst1x8(S: TPjgState; Cmp, Dpos, IY: Integer): Integer;
function Dc1dDctPredictor(S: TPjgState; Cmp, Dpos: Integer): Integer;

// --- DC prediction ---
function PredictDc(S: TPjgState): Boolean;
function UnpredictDc(S: TPjgState): Boolean;

// --- coefficient bookkeeping ---
function CheckValueRange(S: TPjgState): Boolean;
function CalcZdstLists(S: TPjgState): Boolean;
procedure GetZerosortScan(S: TPjgState; SV: PByte; Cmp: Integer);

// --- header optimization ---
function OptimizeHeader(S: TPjgState): Boolean;
function UnoptimizeHeader(S: TPjgState): Boolean;

// --- context helpers ---
procedure AavrgPrepare(var Ctx: TAavrgCtx; AbsStore: PWordArray; S: TPjgState; Cmp: Integer);
function AavrgContext(const Ctx: TAavrgCtx; Pos, PY, PX, RX: Integer): Integer;
function LakhContext(const CoeffsX, CoeffsA: TCoeffPtrs; AOffset: Integer;
  const PredCf: TPredCf; Pos: Integer): Integer;
procedure GetContextNnb(Pos, W: Integer; var A, B: Integer);

implementation

uses
  PackJPG.Tables, PackJPG.DCT;

{==============================================================================
  IDCT
 ==============================================================================}

function AdaptIcos(S: TPjgState): Boolean;
var
  Quant: array[0..63] of Word;
  Cmp, IPos: Integer;
begin
  for Cmp := 0 to S.CmpC - 1 do
  begin
    for IPos := 0 to 63 do
    begin
      Quant[IPos] := S.CmpNfo[Cmp].QTable[ZIGZAG[IPos]];
      if Quant[IPos] >= 2048 then
        Quant[IPos] := 0;
    end;
    for IPos := 0 to (64 * 64) - 1 do
      S.AdptIdct8x8[Cmp][IPos] := ICOS_IDCT_8X8[IPos] * Quant[IPos mod 64];
    for IPos := 0 to (8 * 8) - 1 do
      S.AdptIdct1x8[Cmp][IPos] := ICOS_IDCT_1X8[IPos] * Quant[(IPos mod 8) * 8];
    for IPos := 0 to (8 * 8) - 1 do
      S.AdptIdct8x1[Cmp][IPos] := ICOS_IDCT_1X8[IPos] * Quant[IPos mod 8];
  end;
  Result := True;
end;

const
  // Coefficient order for the 8x1 and 1x8 transforms (the C++ unrolls these).
  IDCT_8X1_ORDER: array[0..7] of Integer = (0, 1, 5, 6, 14, 15, 27, 28);
  IDCT_1X8_ORDER: array[0..7] of Integer = (0, 2, 3, 9, 10, 20, 21, 35);

function Idct2dFst8x1(S: TPjgState; Cmp, Dpos, IX: Integer): Integer;
var
  IXY, I: Integer;
begin
  IXY := IX shl 3;
  Result := 0;
  for I := 0 to 7 do
    Result := Result + S.CollData[Cmp, IDCT_8X1_ORDER[I]][Dpos] *
      S.AdptIdct8x1[Cmp][IXY + I];
end;

function Idct2dFst1x8(S: TPjgState; Cmp, Dpos, IY: Integer): Integer;
var
  IXY, I: Integer;
begin
  IXY := IY shl 3;
  Result := 0;
  for I := 0 to 7 do
    Result := Result + S.CollData[Cmp, IDCT_1X8_ORDER[I]][Dpos] *
      S.AdptIdct1x8[Cmp][IXY + I];
end;

function Dc1dDctPredictor(S: TPjgState; Cmp, Dpos: Integer): Integer;
var
  W, PX, PY: Integer;
  Pred, PA, PB, XA, XB, Swap: Integer;
begin
  W := S.CmpNfo[Cmp].BCH;
  PX := Dpos mod W;
  PY := Dpos div W;

  PA := 0; PB := 0; XA := 0; XB := 0;

  // Store the current block's DC coefficient and zero it, so the 1D
  // transforms below see only the AC content.
  Swap := S.CollData[Cmp, 0][Dpos];
  S.CollData[Cmp, 0][Dpos] := 0;

  // Calculate the prediction.
  if (PX > 0) and (PY > 0) then
  begin
    PA := Idct2dFst8x1(S, Cmp, Dpos - 1, 7);
    PB := Idct2dFst1x8(S, Cmp, Dpos - W, 7);
    XA := Idct2dFst8x1(S, Cmp, Dpos, 0);
    XB := Idct2dFst1x8(S, Cmp, Dpos, 0);
    Pred := ((PA - XA) + (PB - XB)) * (8 div 2);
  end
  else if PX > 0 then
  begin
    PA := Idct2dFst8x1(S, Cmp, Dpos - 1, 7);
    XA := Idct2dFst8x1(S, Cmp, Dpos, 0);
    Pred := (PA - XA) * 8;
  end
  else if PY > 0 then
  begin
    PB := Idct2dFst1x8(S, Cmp, Dpos - W, 7);
    XB := Idct2dFst1x8(S, Cmp, Dpos, 0);
    Pred := (PB - XB) * 8;
  end
  else
    Pred := 0;

  // Write back the current DCT coefficient.
  S.CollData[Cmp, 0][Dpos] := SmallInt(Swap);

  // Clamp and quantize the predictor.
  Pred := CLAMPED(-(1024 * DCT_RSC_FACTOR), (1016 * DCT_RSC_FACTOR), Pred);
  Pred := Pred div S.CmpNfo[Cmp].QTable[0];
  Pred := DctRescale(Pred);

  Result := Pred;
end;

{==============================================================================
  DC prediction
 ==============================================================================}

function PredictDc(S: TPjgState): Boolean;
var
  Cmp, Dpos: Integer;
  AbsMaxP, AbsMaxN, CorrF, V: Integer;
begin
  // Store the prediction error instead of the DC value.
  for Cmp := 0 to S.CmpC - 1 do
  begin
    AbsMaxP := MaxV(S.CmpNfo[Cmp].QTable, 0);
    AbsMaxN := -AbsMaxP;
    CorrF := (2 * AbsMaxP) + 1;

    for Dpos := S.CmpNfo[Cmp].BC - 1 downto 1 do
    begin
      V := S.CollData[Cmp, 0][Dpos] - Dc1dDctPredictor(S, Cmp, Dpos);
      if V > AbsMaxP then
        Dec(V, CorrF)
      else if V < AbsMaxN then
        Inc(V, CorrF);
      S.CollData[Cmp, 0][Dpos] := SmallInt(V);
    end;
  end;
  Result := True;
end;

function UnpredictDc(S: TPjgState): Boolean;
var
  Cmp, Dpos: Integer;
  AbsMaxP, AbsMaxN, CorrF, V: Integer;
begin
  // Remove the prediction, store the DC value instead of the error.
  for Cmp := 0 to S.CmpC - 1 do
  begin
    AbsMaxP := MaxV(S.CmpNfo[Cmp].QTable, 0);
    AbsMaxN := -AbsMaxP;
    CorrF := (2 * AbsMaxP) + 1;

    for Dpos := 1 to S.CmpNfo[Cmp].BC - 1 do
    begin
      V := S.CollData[Cmp, 0][Dpos] + Dc1dDctPredictor(S, Cmp, Dpos);
      // Fix the range.
      if V > AbsMaxP then
        Dec(V, CorrF)
      else if V < AbsMaxN then
        Inc(V, CorrF);
      S.CollData[Cmp, 0][Dpos] := SmallInt(V);
    end;
  end;
  Result := True;
end;

{==============================================================================
  Coefficient bookkeeping
 ==============================================================================}

function CheckValueRange(S: TPjgState): Boolean;
var
  Cmp, BPos, Dpos, BC, AbsMax, Bad: Integer;
  Lo, Hi, V: Integer;
  Data: PSmallIntArray;
begin
  // Out of range should never happen with unmodified JPEGs.
  for Cmp := 0 to S.CmpC - 1 do
    for BPos := 0 to 63 do
    begin
      BC := S.CmpNfo[Cmp].BC;
      if BC = 0 then
        Continue;
      AbsMax := MaxV(S.CmpNfo[Cmp].QTable, BPos);
      Data := S.CollData[Cmp, BPos];
      Lo := Data[0];
      Hi := Data[0];
      for Dpos := 1 to BC - 1 do
      begin
        V := Data[Dpos];
        if V < Lo then Lo := V;
        if V > Hi then Hi := V;
      end;
      if (Hi > AbsMax) or (Lo < -AbsMax) then
      begin
        if Hi > AbsMax then Bad := Hi else Bad := Lo;
        Exit(S.FailFmt('value out of range error: cmp%d, frq%d, val %d, max %d',
          [Cmp, BPos, Bad, AbsMax]));
      end;
    end;

  Result := True;
end;

function CalcZdstLists(S: TPjgState): Boolean;
var
  Cmp, BPos, Dpos, BX, BY, BC: Integer;
begin
  for Cmp := 0 to S.CmpC - 1 do
  begin
    BC := S.CmpNfo[Cmp].BC;
    if BC > 0 then
      FillChar(S.ZdstData[Cmp][0], BC, 0);
    for BPos := 1 to 63 do
    begin
      BX := UNZIGZAG[BPos] mod 8;
      BY := UNZIGZAG[BPos] div 8;
      if BX = 0 then
      begin
        for Dpos := 0 to BC - 1 do
          if S.CollData[Cmp, BPos][Dpos] <> 0 then
            Inc(S.ZdstYLow[Cmp][Dpos]);
      end
      else if BY = 0 then
      begin
        for Dpos := 0 to BC - 1 do
          if S.CollData[Cmp, BPos][Dpos] <> 0 then
            Inc(S.ZdstXLow[Cmp][Dpos]);
      end
      else
      begin
        for Dpos := 0 to BC - 1 do
          if S.CollData[Cmp, BPos][Dpos] <> 0 then
            Inc(S.ZdstData[Cmp][Dpos]);
      end;
    end;
  end;
  Result := True;
end;

procedure GetZerosortScan(S: TPjgState; SV: PByte; Cmp: Integer);
var
  ZDist: array[0..63] of Cardinal;
  BC, BPos, Dpos, I: Integer;
  Done: Boolean;
  SwapC: Cardinal;
  SwapB: Byte;
begin
  BC := S.CmpNfo[Cmp].BC;

  // Preset sv and zdist.
  for I := 0 to 63 do
  begin
    SV[I] := Byte(I);
    ZDist[I] := 0;
  end;

  // Count zeroes for each frequency.
  for BPos := 0 to 63 do
    for Dpos := 0 to BC - 1 do
      if S.CollData[Cmp, BPos][Dpos] = 0 then
        Inc(ZDist[BPos]);

  // Bubble sort according to the count of zeroes (descending order).
  // Positions 0 and 1 are left in place, hence the loop starting at 2.
  Done := False;
  while not Done do
  begin
    Done := True;
    for I := 2 to 63 do
      if ZDist[I] < ZDist[I - 1] then
      begin
        SwapC := ZDist[I];
        ZDist[I] := ZDist[I - 1];
        ZDist[I - 1] := SwapC;

        SwapB := SV[I];
        SV[I] := SV[I - 1];
        SV[I - 1] := SwapB;

        Done := False;
      end;
  end;
end;

{==============================================================================
  Header optimization
 ==============================================================================}

function OptimizeHeader(S: TPjgState): Boolean;
var
  AType: Byte;
  Len, HPos, FPos, Skip, SPos: Cardinal;
  I: Integer;
begin
  // Search for DHT (FFC4) and DQT (FFDB) marker segments.
  HPos := 0;
  while Integer(HPos) + 4 <= S.Hdrs do
  begin
    AType := S.HdrData[HPos + 1];
    Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));

    if AType = $C4 then
    begin
      // DHT
      FPos := HPos + Len; // reassign length to end position
      Inc(HPos, 4);       // skip marker and length
      while HPos < FPos do
      begin
        Inc(HPos);
        // Table found - compare with each of the four standard tables.
        for I := 0 to 3 do
        begin
          SPos := 0;
          while SPos < STD_HUFF_LENGTHS[I] do
          begin
            if S.HdrData[HPos + SPos] <> STD_HUFF_TABLES[I][SPos] then
              Break;
            Inc(SPos);
          end;
          // Check if the comparison was ok.
          if SPos <> STD_HUFF_LENGTHS[I] then
            Continue;

          // The table matches standard table number I, so it can be replaced.
          S.HdrData[HPos + 0] := Byte(STD_HUFF_LENGTHS[I] - 16 - I);
          S.HdrData[HPos + 1] := Byte(I);
          for SPos := 2 to STD_HUFF_LENGTHS[I] - 1 do
            S.HdrData[HPos + SPos] := $00;
          Break;
        end;

        Skip := 16;
        for I := 0 to 15 do
          Inc(Skip, S.HdrData[HPos + Cardinal(I)]);
        Inc(HPos, Skip);
      end;
    end
    else if AType = $DB then
    begin
      // DQT
      FPos := HPos + Len;
      Inc(HPos, 4);
      while HPos < FPos do
      begin
        I := S.HdrData[HPos] shr 4;   // LBITS( x, 4 )
        Inc(HPos);
        if I = 1 then
        begin
          // Get out for 16 bit precision.
          Inc(HPos, 128);
          Continue;
        end;
        // Do diff coding for 8 bit precision.
        SPos := 63;
        while SPos > 0 do
        begin
          S.HdrData[HPos + SPos] := Byte(S.HdrData[HPos + SPos] - S.HdrData[HPos + SPos - 1]);
          Dec(SPos);
        end;
        Inc(HPos, 64);
      end;
    end
    else
      Inc(HPos, Len); // skip segment
  end;

  Result := True;
end;

function UnoptimizeHeader(S: TPjgState): Boolean;
var
  AType: Byte;
  Len, HPos, FPos, Skip, SPos: Cardinal;
  I: Integer;
begin
  HPos := 0;
  while Integer(HPos) + 4 <= S.Hdrs do
  begin
    AType := S.HdrData[HPos + 1];
    Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));

    if AType = $C4 then
    begin
      // DHT
      FPos := HPos + Len;
      Inc(HPos, 4);
      while HPos < FPos do
      begin
        Inc(HPos);
        // Table found - check if modified.
        if S.HdrData[HPos] > 2 then
        begin
          // Reinsert the standard table.
          I := S.HdrData[HPos + 1];
          { The C++ indexes std_huff_lengths[i] with an unchecked byte. For a
            well formed stream i is 0..3, because OptimizeHeader put it there
            and a valid Huffman table can never have more than two codes of
            length one (so HdrData[HPos] > 2 only happens for a table this
            code marked itself). A corrupt .pjg can still land here with i up
            to 255 and read past the table, so the range is checked. }
          if I <= 3 then
            for SPos := 0 to STD_HUFF_LENGTHS[I] - 1 do
              S.HdrData[HPos + SPos] := STD_HUFF_TABLES[I][SPos];
        end;

        Skip := 16;
        for I := 0 to 15 do
          Inc(Skip, S.HdrData[HPos + Cardinal(I)]);
        Inc(HPos, Skip);
      end;
    end
    else if AType = $DB then
    begin
      // DQT
      FPos := HPos + Len;
      Inc(HPos, 4);
      while HPos < FPos do
      begin
        I := S.HdrData[HPos] shr 4;
        Inc(HPos);
        if I = 1 then
        begin
          Inc(HPos, 128);
          Continue;
        end;
        // Undo diff coding for 8 bit precision.
        for SPos := 1 to 63 do
          S.HdrData[HPos + SPos] := Byte(S.HdrData[HPos + SPos] + S.HdrData[HPos + SPos - 1]);
        Inc(HPos, 64);
      end;
    end
    else
      Inc(HPos, Len);
  end;

  Result := True;
end;

{==============================================================================
  Context helpers
 ==============================================================================}

procedure AavrgPrepare(var Ctx: TAavrgCtx; AbsStore: PWordArray; S: TPjgState; Cmp: Integer);
var
  W: Integer;
begin
  W := S.CmpNfo[Cmp].BCH;
  Ctx.Store := AbsStore;

  // Offsets of all prediction positions.
  Ctx.Offs[0] :=  0 + ((-2) * W); // top-top
  Ctx.Offs[1] := -1 + ((-1) * W); // top-left
  Ctx.Offs[2] :=  0 + ((-1) * W); // top
  Ctx.Offs[3] :=  1 + ((-1) * W); // top-right
  Ctx.Offs[4] := -2 + (( 0) * W); // left-left
  Ctx.Offs[5] := -1 + (( 0) * W); // left

  // Context weighting factors.
  Ctx.Weights[0] := ABS_CTX_WEIGHTS_LUM[0][0][2]; // top-top
  Ctx.Weights[1] := ABS_CTX_WEIGHTS_LUM[0][1][1]; // top-left
  Ctx.Weights[2] := ABS_CTX_WEIGHTS_LUM[0][1][2]; // top
  Ctx.Weights[3] := ABS_CTX_WEIGHTS_LUM[0][1][3]; // top-right
  Ctx.Weights[4] := ABS_CTX_WEIGHTS_LUM[0][2][0]; // left-left
  Ctx.Weights[5] := ABS_CTX_WEIGHTS_LUM[0][2][1]; // left
end;

function AavrgContext(const Ctx: TAavrgCtx; Pos, PY, PX, RX: Integer): Integer;
var
  CtxAvr, WCtx, WCurr: Integer;

  procedure Acc(K: Integer);
  begin
    WCurr := Ctx.Weights[K];
    Inc(CtxAvr, Ctx.Store[Ctx.Offs[K] + Pos] * WCurr);
    Inc(WCtx, WCurr);
  end;

begin
  CtxAvr := 0;
  WCtx := 0;

  // Different cases due to edge treatment.
  if PY >= 2 then
  begin
    Acc(0);
    Acc(2);
    if PX >= 2 then
    begin
      Acc(1); Acc(4); Acc(5);
    end
    else if PX = 1 then
    begin
      Acc(1); Acc(5);
    end;
    if RX >= 1 then
      Acc(3);
  end
  else if PY = 1 then
  begin
    Acc(2);
    if PX >= 2 then
    begin
      Acc(1); Acc(4); Acc(5);
    end
    else if PX = 1 then
    begin
      Acc(1); Acc(5);
    end;
    if RX >= 1 then
      Acc(3);
  end
  else
  begin
    if PX >= 2 then
    begin
      Acc(4); Acc(5);
    end
    else if PX = 1 then
      Acc(5);
  end;

  // Return the average context.
  if WCtx <> 0 then
    Result := (CtxAvr + (WCtx div 2)) div WCtx
  else
    Result := 0;
end;

function LakhContext(const CoeffsX, CoeffsA: TCoeffPtrs; AOffset: Integer;
  const PredCf: TPredCf; Pos: Integer): Integer;
var
  Pred, P: Integer;
begin
  P := Pos + AOffset; // the C++ folds this offset into the coeffs_a pointers
  Pred := 0;

  // Calculate the partial prediction. The alternating signs come from the
  // 1D DCT basis: even rows add, odd rows subtract.
  Dec(Pred, (CoeffsX[1][Pos] + CoeffsA[1][P]) * PredCf[1]);
  Dec(Pred, (CoeffsX[2][Pos] - CoeffsA[2][P]) * PredCf[2]);
  Dec(Pred, (CoeffsX[3][Pos] + CoeffsA[3][P]) * PredCf[3]);
  Dec(Pred, (CoeffsX[4][Pos] - CoeffsA[4][P]) * PredCf[4]);
  Dec(Pred, (CoeffsX[5][Pos] + CoeffsA[5][P]) * PredCf[5]);
  Dec(Pred, (CoeffsX[6][Pos] - CoeffsA[6][P]) * PredCf[6]);
  Dec(Pred, (CoeffsX[7][Pos] + CoeffsA[7][P]) * PredCf[7]);

  // Normalize / quantize the partial prediction.
  if Pred > 0 then
    Pred := (Pred + (PredCf[0] div 2)) div PredCf[0]
  else
    Pred := (Pred - (PredCf[0] div 2)) div PredCf[0];

  // Complete the prediction.
  Inc(Pred, CoeffsA[0][P]);

  Result := Pred;
end;

procedure GetContextNnb(Pos, W: Integer; var A, B: Integer);
begin
  // Coordinates for a simple 2D context.
  if Pos = 0 then
  begin
    A := -1;
    B := -1;
  end
  else if (Pos mod W) = 0 then
  begin
    B := Pos - W;
    if Pos >= (W shl 1) then
      A := Pos - (W shl 1)
    else
      A := B;
  end
  else if Pos < W then
  begin
    A := Pos - 1;
    if Pos >= 2 then
      B := Pos - 2
    else
      B := A;
  end
  else
  begin
    A := Pos - 1;
    B := Pos - W;
  end;
end;

end.
