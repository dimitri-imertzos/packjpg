{==============================================================================
  PackJPG.PjgEncode  -  Delphi port of packjpg.cpp, part 5a of 6

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 7365-8125: the PJG side of compression, where the
  coefficient data is fed through the context models into the arithmetic
  coder. This is where packJPG actually earns its compression ratio.

    pjg_encode_zstscan   -> PjgEncodeZstScan   (frequency scan order)
    pjg_encode_zdst_high -> PjgEncodeZdstHigh  (non-zero counts, 7x7 block)
    pjg_encode_zdst_low  -> PjgEncodeZdstLow   (non-zero counts, row/column)
    pjg_encode_dc        -> PjgEncodeDc
    pjg_encode_ac_high   -> PjgEncodeAcHigh    (the 7x7 AC bands)
    pjg_encode_ac_low    -> PjgEncodeAcLow     (first row / first column)
    pjg_encode_generic   -> PjgEncodeGeneric   (8 bit byte streams)
    pjg_encode_bit       -> PjgEncodeBit

  The decoder is in PackJPG.PjgDecode and mirrors every one of these
  statement for statement. The two must stay in lockstep: any change to a
  context calculation here has to be made there too, or streams stop
  round-tripping.

  Version-gated features
    PjgUseCrossCompNow (v4.0)  - Cb/Cr use the luma bit length at the same
      position as extra context. Only when the geometry matches exactly
      (4:4:4); 4:2:x downsampling averages chroma and weakens the correlation,
      so it is gated on equal block counts.
    PjgUseDiagDcNow (v4.0b)    - four diagonal-variance buckets multiply the
      DC context space. Gated on the 0x02 sub-marker so v4.0a files still
      decode.

  Pointer arithmetic
    As in PackJPG.Predict, the C++ neighbour pointers (sgn_store - 1,
    sgn_store - w) deliberately point before their buffer. Here they are
    integer offsets applied at the point of access.
 ==============================================================================}
unit PackJPG.PjgEncode;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.AriCoder, PackJPG.State, PackJPG.Predict;

function PjgEncodeZstScan(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeZdstHigh(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeZdstLow(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeDc(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeAcHigh(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeAcLow(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
function PjgEncodeGeneric(S: TPjgState; Enc: TPjgAriEncoder; Data: PByte; Len: Integer): Boolean;
function PjgEncodeBit(S: TPjgState; Enc: TPjgAriEncoder; Bit: Byte): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.DCT;

{==============================================================================
  Frequency scan order
 ==============================================================================}

function PjgEncodeZstScan(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  Model: TPjgModelS;
  FreqList: array[0..63] of Byte;
  TPos, CPos, C, I: Integer;
begin
  // Calculate the zero sort scan.
  GetZerosortScan(S, @S.ZsrtScan[Cmp][0], Cmp);

  // Preset freqlist.
  for I := 0 to 63 do
    FreqList[I] := STDSCAN[I];

  Model := TPjgModelS.Create(64, 64, 1, 255);
  try
    // Encode the scan order.
    for I := 1 to 63 do
    begin
      // Reduce the range of the model.
      Model.ExcludeSymbols(64 - I);

      // Compare the remaining list to the remaining scan.
      TPos := 0;
      C := I;
      while C < 64 do
      begin
        // Search the next value <> 0 in the list.
        Inc(TPos);
        while FreqList[TPos] = 0 do
          Inc(TPos);
        // Get out if not a match.
        if FreqList[TPos] <> S.ZsrtScan[Cmp][C] then
          Break;
        Inc(C);
      end;

      if C = 64 then
      begin
        // The remaining list is in sorted scan order: encode zero and exit.
        EncodeAri(Enc, Model, 0);
        Break;
      end;

      // The list is not sorted, so the next position has to be encoded.
      CPos := 1;
      TPos := 0;
      while FreqList[TPos] <> S.ZsrtScan[Cmp][I] do
      begin
        if FreqList[TPos] <> 0 then
          Inc(CPos);
        Inc(TPos);
      end;
      // Remove from the list.
      FreqList[TPos] := 0;

      // Encode the coded position in the list.
      EncodeAri(Enc, Model, CPos);
      Model.ShiftContext(CPos);
    end;
  finally
    Model.Free;
  end;

  // Set the zero sort scan as the frequency scan.
  S.FreqScan[Cmp] := @S.ZsrtScan[Cmp][0];

  Result := True;
end;

{==============================================================================
  Zero distribution lists
 ==============================================================================}

function PjgEncodeZdstHigh(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  Model: TPjgModelS;
  ZdstLs: PByte;
  Dpos, A, B, BC, W: Integer;
begin
  Model := TPjgModelS.Create(49 + 1, 25 + 1, 1, 255);
  try
    ZdstLs := @S.ZdstData[Cmp][0];
    W := S.CmpNfo[Cmp].BCH;
    BC := S.CmpNfo[Cmp].BC;

    // Arithmetic encode the zero distribution list.
    for Dpos := 0 to BC - 1 do
    begin
      // Context modelling: use the average of above and left as context.
      GetContextNnb(Dpos, W, A, B);
      if A >= 0 then A := ZdstLs[A] else A := 0;
      if B >= 0 then B := ZdstLs[B] else B := 0;
      Model.ShiftContext((A + B + 2) div 4);
      EncodeAri(Enc, Model, ZdstLs[Dpos]);
    end;
  finally
    Model.Free;
  end;

  Result := True;
end;

function PjgEncodeZdstLow(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  Model: TPjgModelS;
  ZdstLsX, ZdstLsY, CtxZdst, CtxEobX, CtxEobY: PByte;
  Dpos, BC: Integer;
begin
  Model := TPjgModelS.Create(8, 8, 2, 255);
  try
    ZdstLsX := @S.ZdstXLow[Cmp][0];
    ZdstLsY := @S.ZdstYLow[Cmp][0];
    CtxEobX := @S.EobxHigh[Cmp][0];
    CtxEobY := @S.EobyHigh[Cmp][0];
    CtxZdst := @S.ZdstData[Cmp][0];
    BC := S.CmpNfo[Cmp].BC;

    // Zero distribution list, first row.
    for Dpos := 0 to BC - 1 do
    begin
      Model.ShiftContext((CtxZdst[Dpos] + 3) div 7);
      Model.ShiftContext(CtxEobX[Dpos]);
      EncodeAri(Enc, Model, ZdstLsX[Dpos]);
    end;
    // Zero distribution list, first column.
    for Dpos := 0 to BC - 1 do
    begin
      Model.ShiftContext((CtxZdst[Dpos] + 3) div 7);
      Model.ShiftContext(CtxEobY[Dpos]);
      EncodeAri(Enc, Model, ZdstLsY[Dpos]);
    end;
  finally
    Model.Free;
  end;

  Result := True;
end;

{==============================================================================
  DC coefficients
 ==============================================================================}

function PjgEncodeDc(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  SegmTab: PByte;
  ModLen: TPjgModelS;
  ModSgn, ModRes: TPjgModelB;
  ZdstLs: PByte;
  Coeffs, YCoeffs: PSmallIntArray;
  AbsvStore: array of Word;
  SgnStore: array of Byte;
  Ctx: TAavrgCtx;
  SgnNbh, SgnNbv: Integer;      // offsets, see the unit header
  CtxAvr, CtxLen, CtxSgn: Integer;
  MaxVal, MaxLen: Integer;
  Dpos, CLen, Absv, Sgn, SNum, Bt, Bp: Integer;
  PX, PY, RX, W, BC: Integer;
  UseCc: Boolean;
  ModLenMaxC, CtxShift, CtxDim: Integer;
  YAbs, YCLen, DiagVar, DiagCtx, TopV, NbV: Integer;
begin
  // v4.0 cross-component DC: Cb/Cr DC uses the Y DC bit length as extra
  // context, only when the geometry matches exactly.
  UseCc := S.PjgUseCrossCompNow and (Cmp <> 0) and (S.CmpC >= 2) and
           (S.CmpNfo[Cmp].BC = S.CmpNfo[0].BC);
  if UseCc then
    YCoeffs := S.CollData[0, 0]
  else
    YCoeffs := nil;

  // Decide the segmentation setting.
  SegmTab := @SEGM_TABLES[S.SegmCnt[Cmp] - 1][0];

  // Get the max absolute value / bit length.
  MaxVal := MaxV(S.CmpNfo[Cmp].QTable, 0);
  MaxLen := PBITLEN_0_1024[MaxVal];

  // Init the models for bit lengths and patterns.
  if S.SegmCnt[Cmp] > MaxLen then
    ModLenMaxC := S.SegmCnt[Cmp]
  else
    ModLenMaxC := MaxLen + 1;
  if UseCc then
    ModLenMaxC := (MaxLen + 1) shl 3;   // compound (ctx_len shl 3) or y_class
  if S.PjgUseDiagDcNow then
    ModLenMaxC := ModLenMaxC shl 2;     // four diagonal-variance buckets
  ModLen := TPjgModelS.Create(MaxLen + 1, ModLenMaxC, 2, 255);

  if S.SegmCnt[Cmp] < 16 then
    ModRes := TPjgModelB.Create(1 shl 4, 2, 255)
  else
    ModRes := TPjgModelB.Create(S.SegmCnt[Cmp], 2, 255);
  ModSgn := TPjgModelB.Create(9, 1, 255);

  try
    BC := S.CmpNfo[Cmp].BC;
    W := S.CmpNfo[Cmp].BCH;

    SetLength(AbsvStore, BC);
    SetLength(SgnStore, BC);
    if BC > 0 then
    begin
      FillChar(AbsvStore[0], BC * SizeOf(Word), 0);
      FillChar(SgnStore[0], BC, 0);
    end;

    // Quick access offsets for the sign context.
    SgnNbh := -1;
    SgnNbv := -W;

    // Context quick access array.
    if BC > 0 then
      AavrgPrepare(Ctx, PWordArray(@AbsvStore[0]), S, Cmp);

    Coeffs := S.CollData[Cmp, 0];
    ZdstLs := @S.ZdstData[Cmp][0];

    // Arithmetic compression loop.
    for Dpos := 0 to BC - 1 do
    begin
      PY := Dpos div W;
      PX := Dpos mod W;
      RX := W - (PX + 1);

      // Segment number from the zero distribution list and segmentation set.
      SNum := SegmTab[ZdstLs[Dpos]];
      // Contexts for the bit length.
      CtxAvr := AavrgContext(Ctx, Dpos, PY, PX, RX);
      CtxLen := PBITLEN_0_1024[CtxAvr];
      CtxShift := CtxLen;
      CtxDim := MaxLen + 1;
      if UseCc then
      begin
        YAbs := Abs(YCoeffs[Dpos]);
        YCLen := PBITLEN_0_1024[YAbs];
        if YCLen > 7 then YCLen := 7;
        CtxShift := (CtxLen shl 3) or YCLen;
        CtxDim := (MaxLen + 1) shl 3;
      end;

      { v4.0b: diagonal / anti-diagonal absolute-value variance taken from
        already-encoded neighbours. |L - T| captures the main-diagonal slope,
        |T - TR| the anti-diagonal slope at the top edge. Both are available
        before encoding in raster order.

        CAREFUL - this does NOT compute an absolute difference, and the port
        must not "fix" that. The C++ macro is

            #define ABS(v1) ( (v1 < 0) ? -v1 : v1 )

        with no parentheses around v1, so ABS( a - b ) expands to

            ( (a - b < 0) ? -a - b : a - b )

        and the negative branch yields -a-b instead of b-a. The values feeding
        it are unsigned coefficient magnitudes, so that branch produces a
        negative contribution rather than a positive one and the bucket
        thresholds below see quite different numbers.

        This is a latent bug in the original v4.0b feature, but it is baked
        into the format: any .pjg carrying the 0x02 sub-marker was encoded
        with these exact context values. Computing a true absolute difference
        here would silently break interoperability with every existing file.
        Reproduced verbatim, deliberately. }
      if S.PjgUseDiagDcNow then
      begin
        DiagVar := 0;
        if PY > 0 then
        begin
          TopV := Ctx.Store[Ctx.Offs[2] + Dpos];
          if PX > 0 then
          begin
            NbV := Integer(Ctx.Store[Ctx.Offs[5] + Dpos]);
            if (NbV - TopV) < 0 then
              Inc(DiagVar, -NbV - TopV)
            else
              Inc(DiagVar, NbV - TopV);
          end;
          if RX > 0 then
          begin
            NbV := Integer(Ctx.Store[Ctx.Offs[3] + Dpos]);
            if (TopV - NbV) < 0 then
              Inc(DiagVar, -TopV - NbV)
            else
              Inc(DiagVar, TopV - NbV);
          end;
        end;
        if DiagVar < 2 then DiagCtx := 0
        else if DiagVar < 8 then DiagCtx := 1
        else if DiagVar < 32 then DiagCtx := 2
        else DiagCtx := 3;
        Inc(CtxShift, DiagCtx * CtxDim);
      end;

      // Shift context / do context modelling.
      ShiftModel(ModLen, CtxShift, SNum);

      if Coeffs[Dpos] = 0 then
        // Simple treatment if the coefficient is zero.
        EncodeAri(Enc, ModLen, 0)
      else
      begin
        // Absolute value, sign and bit length of the current coefficient.
        Absv := Abs(Coeffs[Dpos]);
        CLen := PBITLEN_0_1024[Absv];
        if Coeffs[Dpos] > 0 then Sgn := 0 else Sgn := 1;
        EncodeAri(Enc, ModLen, CLen);
        // Residual: the first set bit must be 1, so start at clen - 2.
        for Bp := CLen - 2 downto 0 do
        begin
          ShiftModel(ModRes, SNum, Bp);
          Bt := (Absv shr Bp) and 1;
          EncodeAri(Enc, ModRes, Bt);
        end;
        // Sign, using the left and top neighbour as context.
        if PX > 0 then CtxSgn := SgnStore[SgnNbh + Dpos] else CtxSgn := 0;
        if PY > 0 then Inc(CtxSgn, 3 * SgnStore[SgnNbv + Dpos]);
        if CtxSgn > 8 then CtxSgn := 8;
        ModSgn.ShiftContext(CtxSgn);
        EncodeAri(Enc, ModSgn, Sgn);
        // Store the absolute value and sign.
        AbsvStore[Dpos] := Word(Absv);
        SgnStore[Dpos] := Byte(Sgn + 1);
      end;
    end;
  finally
    ModLen.Free;
    ModRes.Free;
    ModSgn.Free;
  end;

  Result := True;
end;

{==============================================================================
  High (7x7) AC coefficients
 ==============================================================================}

function PjgEncodeAcHigh(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  SegmTab: PByte;
  ModLen: TPjgModelS;
  ModSgn, ModRes: TPjgModelB;
  ZdstLs: array of Byte;      // local copy, decremented as we go
  EobX, EobY: PByte;
  Coeffs, YCoeffs: PSmallIntArray;
  AbsvStore: array of Word;
  SgnStore: array of Byte;
  Ctx: TAavrgCtx;
  SgnNbh, SgnNbv: Integer;
  CtxAvr, CtxLen, CtxSgn: Integer;
  MaxVal, MaxLen: Integer;
  BPos, Dpos, CLen, Absv, Sgn, SNum, Bt, Bp, I: Integer;
  BX, BY, PX, PY, RX, W, BC: Integer;
  UseCc: Boolean;
  ModLenMaxC, CtxShift: Integer;
  YAbs, YCLen, Diag: Integer;
begin
  { v4.0 cross-component: Cb/Cr on the sequential path use Y's bit length at
    the same (bpos, dpos) as extra context. Only for matching geometry. }
  UseCc := S.PjgUseCrossCompNow and (Cmp <> 0) and (S.CmpC >= 2) and
           (S.CmpNfo[Cmp].BC = S.CmpNfo[0].BC);
  YCoeffs := nil;

  SegmTab := @SEGM_TABLES[S.SegmCnt[Cmp] - 1][0];

  if S.SegmCnt[Cmp] > 11 then
    ModLenMaxC := S.SegmCnt[Cmp]
  else
    ModLenMaxC := 11;
  if UseCc then
    ModLenMaxC := 128;
  ModLen := TPjgModelS.Create(11, ModLenMaxC, 2, 255);

  if S.SegmCnt[Cmp] < 16 then
    ModRes := TPjgModelB.Create(1 shl 4, 2, 255)
  else
    ModRes := TPjgModelB.Create(S.SegmCnt[Cmp], 2, 255);
  ModSgn := TPjgModelB.Create(27, 1, 255);

  try
    BC := S.CmpNfo[Cmp].BC;
    W := S.CmpNfo[Cmp].BCH;

    SetLength(AbsvStore, BC);
    SetLength(SgnStore, BC);
    SetLength(ZdstLs, BC);

    SgnNbh := -1;
    SgnNbv := -W;

    EobX := @S.EobxHigh[Cmp][0];
    EobY := @S.EobyHigh[Cmp][0];

    // Preset the x/y eobs.
    if BC > 0 then
    begin
      FillChar(EobX[0], BC, 0);
      FillChar(EobY[0], BC, 0);
      // Local copy of the zero distribution list.
      Move(S.ZdstData[Cmp][0], ZdstLs[0], BC);
    end;

    // Work through the bands in order of the frequency scan.
    for I := 1 to 63 do
    begin
      BPos := S.FreqScan[Cmp][I];
      BX := UNZIGZAG[BPos] mod 8;
      BY := UNZIGZAG[BPos] div 8;

      if (BX = 0) or (BY = 0) then
        Continue; // these are processed elsewhere

      // Preset the absolute value / sign storage.
      if BC > 0 then
      begin
        FillChar(AbsvStore[0], BC * SizeOf(Word), 0);
        FillChar(SgnStore[0], BC, 0);
        AavrgPrepare(Ctx, PWordArray(@AbsvStore[0]), S, Cmp);
      end;

      Coeffs := S.CollData[Cmp, BPos];
      if UseCc then
        YCoeffs := S.CollData[0, BPos];

      MaxVal := MaxV(S.CmpNfo[Cmp].QTable, BPos);
      MaxLen := PBITLEN_0_1024[MaxVal];

      // Arithmetic compression loop.
      for Dpos := 0 to BC - 1 do
      begin
        // Skip if beyond eob.
        if ZdstLs[Dpos] = 0 then
          Continue;

        PY := Dpos div W;
        PX := Dpos mod W;
        RX := W - (PX + 1);

        SNum := SegmTab[ZdstLs[Dpos]];
        CtxAvr := AavrgContext(Ctx, Dpos, PY, PX, RX);
        CtxLen := PBITLEN_0_1024[CtxAvr];
        CtxShift := CtxLen;
        if UseCc then
        begin
          YAbs := Abs(YCoeffs[Dpos]);
          YCLen := PBITLEN_0_1024[YAbs];
          if YCLen > 7 then YCLen := 7;
          CtxShift := (CtxLen shl 3) or YCLen;
        end;

        ShiftModel(ModLen, CtxShift, SNum);
        ModLen.ExcludeSymbols(MaxLen);

        if Coeffs[Dpos] = 0 then
          EncodeAri(Enc, ModLen, 0)
        else
        begin
          Absv := Abs(Coeffs[Dpos]);
          CLen := PBITLEN_0_1024[Absv];
          if Coeffs[Dpos] > 0 then Sgn := 0 else Sgn := 1;
          EncodeAri(Enc, ModLen, CLen);
          for Bp := CLen - 2 downto 0 do
          begin
            ShiftModel(ModRes, SNum, Bp);
            Bt := (Absv shr Bp) and 1;
            EncodeAri(Enc, ModRes, Bt);
          end;
          // Sign: left + top + top-left diagonal context.
          if PX > 0 then CtxSgn := SgnStore[SgnNbh + Dpos] else CtxSgn := 0;
          if PY > 0 then Inc(CtxSgn, 3 * SgnStore[SgnNbv + Dpos]);
          if (PX > 0) and (PY > 0) then
          begin
            Diag := SgnStore[Dpos - 1 - W];
            if Diag > 0 then
              Inc(CtxSgn, 9 * Diag);
          end;
          if CtxSgn > 26 then CtxSgn := 26;
          ModSgn.ShiftContext(CtxSgn);
          EncodeAri(Enc, ModSgn, Sgn);
          // Store the absolute value and sign, decrement zdst.
          AbsvStore[Dpos] := Word(Absv);
          SgnStore[Dpos] := Byte(Sgn + 1);
          Dec(ZdstLs[Dpos]);
          // Recalculate the x/y eob.
          if BX > EobX[Dpos] then EobX[Dpos] := Byte(BX);
          if BY > EobY[Dpos] then EobY[Dpos] := Byte(BY);
        end;
      end;

      // Flush the models.
      ModLen.FlushModel;
      ModRes.FlushModel;
      ModSgn.FlushModel;
    end;
  finally
    ModLen.Free;
    ModRes.Free;
    ModSgn.Free;
  end;

  Result := True;
end;

{==============================================================================
  First row / first column AC coefficients
 ==============================================================================}

function PjgEncodeAcLow(S: TPjgState; Enc: TPjgAriEncoder; Cmp: Integer): Boolean;
var
  ModLen: TPjgModelS;
  ModSgn, ModRes, ModTop: TPjgModelB;
  ZdstLs: PByte;
  Coeffs, YCoeffs: PSmallIntArray;
  CoeffsX, CoeffsA: TCoeffPtrs;
  PredCf: TPredCf;
  AOffset: Integer;         // the C++ folds this into the coeffs_a pointers
  CtxLak, CtxAbs, CtxLen, CtxRes, CtxSgn: Integer;
  MaxValP, MaxValN, MaxLen, ThrsBp: Integer;
  EdgeIsX: Boolean;         // the C++ int* edge_c aliases &p_x or &p_y
  EdgeV: Integer;
  BPos, Dpos, CLen, Absv, Sgn, Bt, Bp, I: Integer;
  BX, BY, PX, PY, W, BC: Integer;
  UseCc: Boolean;
  ModLenMaxC, CtxShift: Integer;
  YAbs, YCLen, K: Integer;
begin
  // v4.0 cross-component: AC-low Cb/Cr use the Y bit length at the same
  // (bpos, dpos).
  UseCc := S.PjgUseCrossCompNow and (Cmp <> 0) and (S.CmpC >= 2) and
           (S.CmpNfo[Cmp].BC = S.CmpNfo[0].BC);
  YCoeffs := nil;

  if S.SegmCnt[Cmp] > 11 then
    ModLenMaxC := S.SegmCnt[Cmp]
  else
    ModLenMaxC := 11;
  if UseCc then
    ModLenMaxC := 128;
  ModLen := TPjgModelS.Create(11, ModLenMaxC, 2, 255);

  ModRes := TPjgModelB.Create(1 shl 4, 2, 255);
  if S.NoisTrs[Cmp] > 4 then
    ModTop := TPjgModelB.Create(1 shl S.NoisTrs[Cmp], 3, 255)
  else
    ModTop := TPjgModelB.Create(1 shl 4, 3, 255);
  ModSgn := TPjgModelB.Create(11, 1, 255);

  try
    BC := S.CmpNfo[Cmp].BC;
    W := S.CmpNfo[Cmp].BCH;

    // Work through each first row / first column band.
    for I := 2 to 15 do
    begin
      // Alternate between the first row and the first column.
      if (I mod 2) = 0 then BX := I div 2 else BX := 0;
      if (I mod 2) = 1 then BY := I div 2 else BY := 0;
      BPos := ZIGZAG[BX + (8 * BY)];

      Coeffs := S.CollData[Cmp, BPos];
      if UseCc then
        YCoeffs := S.CollData[0, BPos];

      // Pointers to the prediction coefficients.
      if BX = 0 then
      begin
        for K := 0 to 7 do
        begin
          CoeffsX[K] := S.CollData[Cmp, ZIGZAG[K + (8 * BY)]];
          CoeffsA[K] := S.CollData[Cmp, ZIGZAG[K + (8 * BY)]];
          PredCf[K] := ICOS_BASE_8X8[K * 8] * S.CmpNfo[Cmp].QTable[ZIGZAG[K + (8 * BY)]];
        end;
        AOffset := -1;
        ZdstLs := @S.ZdstYLow[Cmp][0];
        EdgeIsX := True;
      end
      else
      begin
        // b_y = 0
        for K := 0 to 7 do
        begin
          CoeffsX[K] := S.CollData[Cmp, ZIGZAG[BX + (8 * K)]];
          CoeffsA[K] := S.CollData[Cmp, ZIGZAG[BX + (8 * K)]];
          PredCf[K] := ICOS_BASE_8X8[K * 8] * S.CmpNfo[Cmp].QTable[ZIGZAG[BX + (8 * K)]];
        end;
        AOffset := -W;
        ZdstLs := @S.ZdstXLow[Cmp][0];
        EdgeIsX := False;
      end;

      // Max bit length and other info.
      MaxValP := MaxV(S.CmpNfo[Cmp].QTable, BPos);
      MaxValN := -MaxValP;
      MaxLen := PBITLEN_0_1024[MaxValP];
      if MaxLen > S.NoisTrs[Cmp] then
        ThrsBp := MaxLen - S.NoisTrs[Cmp]
      else
        ThrsBp := 0;

      // Arithmetic compression loop.
      for Dpos := 0 to BC - 1 do
      begin
        // Skip if beyond eob.
        if ZdstLs[Dpos] = 0 then
          Continue;

        PY := Dpos div W;
        PX := Dpos mod W;

        // Edge treatment / Lakhani context.
        if EdgeIsX then EdgeV := PX else EdgeV := PY;
        if EdgeV > 0 then
          CtxLak := LakhContext(CoeffsX, CoeffsA, AOffset, PredCf, Dpos)
        else
          CtxLak := 0;
        CtxLak := CLAMPED(MaxValN, MaxValP, CtxLak);
        CtxLen := PBITLEN_N2048_2047[CtxLak];
        CtxShift := CtxLen;
        if UseCc then
        begin
          YAbs := Abs(YCoeffs[Dpos]);
          YCLen := PBITLEN_0_1024[YAbs];
          if YCLen > 7 then YCLen := 7;
          CtxShift := (CtxLen shl 3) or YCLen;
        end;

        ShiftModel(ModLen, CtxShift, ZdstLs[Dpos]);
        ModLen.ExcludeSymbols(MaxLen);

        if Coeffs[Dpos] = 0 then
          EncodeAri(Enc, ModLen, 0)
        else
        begin
          Absv := Abs(Coeffs[Dpos]);
          CLen := PBITLEN_N2048_2047[Absv];
          if Coeffs[Dpos] > 0 then Sgn := 0 else Sgn := 1;
          EncodeAri(Enc, ModLen, CLen);

          // Residual: the first set bit must be 1, so start at clen - 2.
          Bp := CLen - 2;
          if Bp >= ThrsBp then CtxRes := 1 else CtxRes := 0;
          CtxAbs := Abs(CtxLak);
          if CtxLak = 0 then CtxSgn := 0
          else if CtxLak > 0 then CtxSgn := 1
          else CtxSgn := 2;

          while Bp >= ThrsBp do
          begin
            ShiftModel(ModTop, CtxAbs shr ThrsBp, CtxRes, CLen - ThrsBp);
            Bt := (Absv shr Bp) and 1;
            EncodeAri(Enc, ModTop, Bt);
            // Update the context.
            CtxRes := CtxRes shl 1;
            if Bt <> 0 then
              CtxRes := CtxRes or 1;
            Dec(Bp);
          end;
          while Bp >= 0 do
          begin
            ShiftModel(ModRes, ZdstLs[Dpos], Bp);
            Bt := (Absv shr Bp) and 1;
            EncodeAri(Enc, ModRes, Bt);
            Dec(Bp);
          end;

          // Encode the sign.
          ShiftModel(ModSgn, CtxLen, CtxSgn);
          EncodeAri(Enc, ModSgn, Sgn);
          // Decrement the number of non-zeroes.
          Dec(ZdstLs[Dpos]);
        end;
      end;

      // Flush the models.
      ModLen.FlushModel;
      ModRes.FlushModel;
      ModTop.FlushModel;
      ModSgn.FlushModel;
    end;
  finally
    ModLen.Free;
    ModRes.Free;
    ModTop.Free;
    ModSgn.Free;
  end;

  Result := True;
end;

{==============================================================================
  Generic data and single bits
 ==============================================================================}

function PjgEncodeGeneric(S: TPjgState; Enc: TPjgAriEncoder; Data: PByte; Len: Integer): Boolean;
var
  Model: TPjgModelS;
  I: Integer;
begin
  Model := TPjgModelS.Create(256 + 1, 256, 1, 255);
  try
    for I := 0 to Len - 1 do
    begin
      EncodeAri(Enc, Model, Data[I]);
      Model.ShiftContext(Data[I]);
    end;
    // Encode the end-of-data symbol (256).
    EncodeAri(Enc, Model, 256);
  finally
    Model.Free;
  end;
  Result := True;
end;

function PjgEncodeBit(S: TPjgState; Enc: TPjgAriEncoder; Bit: Byte): Boolean;
var
  Model: TPjgModelB;
begin
  Model := TPjgModelB.Create(1, -1, 255);
  try
    EncodeAri(Enc, Model, Bit);
  finally
    Model.Free;
  end;
  Result := True;
end;

end.
