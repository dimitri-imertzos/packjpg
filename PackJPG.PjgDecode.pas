{==============================================================================
  PackJPG.PjgDecode  -  Delphi port of packjpg.cpp, part 5b of 6

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 8125-8935: the mirror image of PackJPG.PjgEncode.

    pjg_decode_zstscan   -> PjgDecodeZstScan
    pjg_decode_zdst_high -> PjgDecodeZdstHigh
    pjg_decode_zdst_low  -> PjgDecodeZdstLow
    pjg_decode_dc        -> PjgDecodeDc
    pjg_decode_ac_high   -> PjgDecodeAcHigh
    pjg_decode_ac_low    -> PjgDecodeAcLow
    pjg_decode_generic   -> PjgDecodeGeneric
    pjg_decode_bit       -> PjgDecodeBit

  Every context calculation here has to match PackJPG.PjgEncode exactly. If
  you change one file, change the other.

  ---------------------------------------------------------------------------
  A DELIBERATE ASYMMETRY - do not "fix" it
  ---------------------------------------------------------------------------
  In the AC-low sign coding the two sides genuinely differ:

      encoder, packjpg.cpp:8056   shift_model( mod_sgn, ctx_len,        ctx_sgn )
      decoder, packjpg.cpp:8808   shift_model( mod_sgn, zdstls[ dpos ], ctx_sgn )

  That looks fatal, and it would be for most models - but mod_sgn is created
  as INIT_MODEL_B( 11, 1 ), i.e. max_order = 1, so internally max_order = 2.
  shift_context then only ever rewrites contexts[2] from contexts[1].links[c],
  and shift_model applies the two contexts in sequence, so the SECOND shift
  completely overwrites the first. Only ctx_sgn survives on either side, which
  is why the format round-trips despite the mismatch.

  It is reproduced verbatim rather than harmonised: the two calls are
  equivalent only because of the model's order, and quietly "correcting" one
  side would create a difference the moment those parameters changed.
 ==============================================================================}
unit PackJPG.PjgDecode;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.AriCoder, PackJPG.State, PackJPG.Predict;

function PjgDecodeZstScan(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeZdstHigh(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeZdstLow(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeDc(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeAcHigh(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeAcLow(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
function PjgDecodeGeneric(S: TPjgState; Dec_: TPjgAriDecoder; out Data: TBytes;
  out Len: Integer): Boolean;
function PjgDecodeBit(S: TPjgState; Dec_: TPjgAriDecoder; out Bit: Byte): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.DCT;

{==============================================================================
  Frequency scan order
 ==============================================================================}

function PjgDecodeZstScan(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
var
  Model: TPjgModelS;
  FreqList: array[0..63] of Byte;
  TPos, CPos, I: Integer;
begin
  // Set the first position in the zero sort scan.
  S.ZsrtScan[Cmp][0] := 0;

  for I := 0 to 63 do
    FreqList[I] := STDSCAN[I];

  Model := TPjgModelS.Create(64, 64, 1, 255);
  try
    I := 1;
    while I < 64 do
    begin
      // Reduce the range of the model.
      Model.ExcludeSymbols(64 - I);

      CPos := DecodeAri(Dec_, Model);
      Model.ShiftContext(CPos);

      if CPos = 0 then
      begin
        // The remaining list is identical to the scan: fill it and exit.
        TPos := 0;
        while I < 64 do
        begin
          repeat
            Inc(TPos);
          until FreqList[TPos] <> 0;
          S.ZsrtScan[Cmp][I] := FreqList[TPos];
          Inc(I);
        end;
        Break;
      end;

      // Decode the position from the list.
      TPos := 0;
      while TPos < 64 do
      begin
        if FreqList[TPos] <> 0 then
          Dec(CPos);
        if CPos = 0 then
          Break;
        Inc(TPos);
      end;

      { A corrupt stream can decode a cpos larger than the number of entries
        still left in the list, which leaves tpos at 64 and reads one past the
        end. The C++ has no guard here. }
      if TPos > 63 then
        TPos := 63;

      // Write the decoded position to the zero sort scan.
      S.ZsrtScan[Cmp][I] := FreqList[TPos];
      // Remove from the list.
      FreqList[TPos] := 0;

      Inc(I);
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

function PjgDecodeZdstHigh(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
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

    for Dpos := 0 to BC - 1 do
    begin
      GetContextNnb(Dpos, W, A, B);
      if A >= 0 then A := ZdstLs[A] else A := 0;
      if B >= 0 then B := ZdstLs[B] else B := 0;
      Model.ShiftContext((A + B + 2) div 4);
      ZdstLs[Dpos] := Byte(DecodeAri(Dec_, Model));
    end;
  finally
    Model.Free;
  end;

  Result := True;
end;

function PjgDecodeZdstLow(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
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

    // First row.
    for Dpos := 0 to BC - 1 do
    begin
      Model.ShiftContext((CtxZdst[Dpos] + 3) div 7);
      Model.ShiftContext(CtxEobX[Dpos]);
      ZdstLsX[Dpos] := Byte(DecodeAri(Dec_, Model));
    end;
    // First column.
    for Dpos := 0 to BC - 1 do
    begin
      Model.ShiftContext((CtxZdst[Dpos] + 3) div 7);
      Model.ShiftContext(CtxEobY[Dpos]);
      ZdstLsY[Dpos] := Byte(DecodeAri(Dec_, Model));
    end;
  finally
    Model.Free;
  end;

  Result := True;
end;

{==============================================================================
  DC coefficients
 ==============================================================================}

function PjgDecodeDc(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
var
  SegmTab: PByte;
  ModLen: TPjgModelS;
  ModSgn, ModRes: TPjgModelB;
  ZdstLs: PByte;
  Coeffs, YCoeffs: PSmallIntArray;
  AbsvStore: array of Word;
  SgnStore: array of Byte;
  Ctx: TAavrgCtx;
  SgnNbh, SgnNbv: Integer;
  CtxAvr, CtxLen, CtxSgn: Integer;
  MaxVal, MaxLen: Integer;
  Dpos, CLen, Absv, Sgn, SNum, Bt, Bp: Integer;
  PX, PY, RX, W, BC: Integer;
  UseCc: Boolean;
  ModLenMaxC, CtxShift, CtxDim: Integer;
  YAbs, YCLen, DiagVar, DiagCtx, TopV, NbV: Integer;
begin
  UseCc := S.PjgUseCrossCompNow and (Cmp <> 0) and (S.CmpC >= 2) and
           (S.CmpNfo[Cmp].BC = S.CmpNfo[0].BC);
  if UseCc then
    YCoeffs := S.CollData[0, 0]
  else
    YCoeffs := nil;

  SegmTab := @SEGM_TABLES[S.SegmCnt[Cmp] - 1][0];

  MaxVal := MaxV(S.CmpNfo[Cmp].QTable, 0);
  MaxLen := PBITLEN_0_1024[MaxVal];

  if S.SegmCnt[Cmp] > MaxLen then
    ModLenMaxC := S.SegmCnt[Cmp]
  else
    ModLenMaxC := MaxLen + 1;
  if UseCc then
    ModLenMaxC := (MaxLen + 1) shl 3;
  if S.PjgUseDiagDcNow then
    ModLenMaxC := ModLenMaxC shl 2;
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
      AavrgPrepare(Ctx, PWordArray(@AbsvStore[0]), S, Cmp);
    end;

    SgnNbh := -1;
    SgnNbv := -W;

    Coeffs := S.CollData[Cmp, 0];
    ZdstLs := @S.ZdstData[Cmp][0];

    for Dpos := 0 to BC - 1 do
    begin
      PY := Dpos div W;
      PX := Dpos mod W;
      RX := W - (PX + 1);

      SNum := SegmTab[ZdstLs[Dpos]];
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

      { v4.0b diagonal context. See the long note in PackJPG.PjgEncode: the
        C++ ABS macro is unparenthesized, so ABS( a - b ) yields -a-b on the
        negative branch rather than b-a. Reproduced exactly, because the
        encoder does the same and the format depends on it. }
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

      ShiftModel(ModLen, CtxShift, SNum);
      // Decode the bit length of the current coefficient.
      CLen := DecodeAri(Dec_, ModLen);

      // Nothing to do when the coefficient is zero - colldata is already 0.
      if CLen <> 0 then
      begin
        // Decoding of the residual. The first set bit is always 1.
        Absv := 1;
        for Bp := CLen - 2 downto 0 do
        begin
          ShiftModel(ModRes, SNum, Bp);
          Bt := DecodeAri(Dec_, ModRes);
          Absv := Absv shl 1;
          if Bt <> 0 then
            Absv := Absv or 1;
        end;
        // Decode the sign (left + top neighbour context).
        if PX > 0 then CtxSgn := SgnStore[SgnNbh + Dpos] else CtxSgn := 0;
        if PY > 0 then Inc(CtxSgn, 3 * SgnStore[SgnNbv + Dpos]);
        if CtxSgn > 8 then CtxSgn := 8;
        ModSgn.ShiftContext(CtxSgn);
        Sgn := DecodeAri(Dec_, ModSgn);
        // Copy to colldata.
        if Sgn = 0 then
          Coeffs[Dpos] := SmallInt(Absv)
        else
          Coeffs[Dpos] := SmallInt(-Absv);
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

function PjgDecodeAcHigh(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
var
  SegmTab: PByte;
  ModLen: TPjgModelS;
  ModSgn, ModRes: TPjgModelB;
  ZdstLs: array of Byte;    // local copy, decremented as we go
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

    SgnNbh := -1;
    SgnNbv := -W;

    { The zero distribution list is copied, exactly as the encoder does. This
      matters: PjgDecodeZdstLow runs straight after this function and uses
      ZdstData as its context, so decrementing the original in place here
      would feed the decoder a context the encoder never saw and desynchronise
      the stream. }
    SetLength(ZdstLs, BC);
    EobX := @S.EobxHigh[Cmp][0];
    EobY := @S.EobyHigh[Cmp][0];

    if BC > 0 then
    begin
      FillChar(EobX[0], BC, 0);
      FillChar(EobY[0], BC, 0);
      Move(S.ZdstData[Cmp][0], ZdstLs[0], BC);
    end;

    for I := 1 to 63 do
    begin
      BPos := S.FreqScan[Cmp][I];
      BX := UNZIGZAG[BPos] mod 8;
      BY := UNZIGZAG[BPos] div 8;

      if (BX = 0) or (BY = 0) then
        Continue;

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

      for Dpos := 0 to BC - 1 do
      begin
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

        CLen := DecodeAri(Dec_, ModLen);

        if CLen <> 0 then
        begin
          Absv := 1;
          for Bp := CLen - 2 downto 0 do
          begin
            ShiftModel(ModRes, SNum, Bp);
            Bt := DecodeAri(Dec_, ModRes);
            Absv := Absv shl 1;
            if Bt <> 0 then
              Absv := Absv or 1;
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
          Sgn := DecodeAri(Dec_, ModSgn);
          if Sgn = 0 then
            Coeffs[Dpos] := SmallInt(Absv)
          else
            Coeffs[Dpos] := SmallInt(-Absv);
          AbsvStore[Dpos] := Word(Absv);
          SgnStore[Dpos] := Byte(Sgn + 1);
          Dec(ZdstLs[Dpos]);
          if BX > EobX[Dpos] then EobX[Dpos] := Byte(BX);
          if BY > EobY[Dpos] then EobY[Dpos] := Byte(BY);
        end;
      end;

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

function PjgDecodeAcLow(S: TPjgState; Dec_: TPjgAriDecoder; Cmp: Integer): Boolean;
var
  ModLen: TPjgModelS;
  ModSgn, ModRes, ModTop: TPjgModelB;
  ZdstLs: PByte;
  Coeffs, YCoeffs: PSmallIntArray;
  CoeffsX, CoeffsA: TCoeffPtrs;
  PredCf: TPredCf;
  AOffset: Integer;
  CtxLak, CtxAbs, CtxLen, CtxRes, CtxSgn: Integer;
  MaxValP, MaxValN, MaxLen, ThrsBp: Integer;
  EdgeIsX: Boolean;
  EdgeV: Integer;
  BPos, Dpos, CLen, Absv, Sgn, Bt, Bp, I: Integer;
  BX, BY, PX, PY, W, BC: Integer;
  UseCc: Boolean;
  ModLenMaxC, CtxShift: Integer;
  YAbs, YCLen, K: Integer;
begin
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

    for I := 2 to 15 do
    begin
      if (I mod 2) = 0 then BX := I div 2 else BX := 0;
      if (I mod 2) = 1 then BY := I div 2 else BY := 0;
      BPos := ZIGZAG[BX + (8 * BY)];

      Coeffs := S.CollData[Cmp, BPos];
      if UseCc then
        YCoeffs := S.CollData[0, BPos];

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

      MaxValP := MaxV(S.CmpNfo[Cmp].QTable, BPos);
      MaxValN := -MaxValP;
      MaxLen := PBITLEN_0_1024[MaxValP];
      if MaxLen > S.NoisTrs[Cmp] then
        ThrsBp := MaxLen - S.NoisTrs[Cmp]
      else
        ThrsBp := 0;

      for Dpos := 0 to BC - 1 do
      begin
        if ZdstLs[Dpos] = 0 then
          Continue;

        PY := Dpos div W;
        PX := Dpos mod W;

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

        CLen := DecodeAri(Dec_, ModLen);

        if CLen <> 0 then
        begin
          Bp := CLen - 2;
          if Bp >= ThrsBp then CtxRes := 1 else CtxRes := 0;
          CtxAbs := Abs(CtxLak);
          if CtxLak = 0 then CtxSgn := 0
          else if CtxLak > 0 then CtxSgn := 1
          else CtxSgn := 2;

          while Bp >= ThrsBp do
          begin
            ShiftModel(ModTop, CtxAbs shr ThrsBp, CtxRes, CLen - ThrsBp);
            Bt := DecodeAri(Dec_, ModTop);
            CtxRes := CtxRes shl 1;
            if Bt <> 0 then
              CtxRes := CtxRes or 1;
            Dec(Bp);
          end;

          // The top bit plane doubles as the accumulator for the value.
          if CtxRes = 0 then
            Absv := 1
          else
            Absv := CtxRes;

          while Bp >= 0 do
          begin
            ShiftModel(ModRes, ZdstLs[Dpos], Bp);
            Bt := DecodeAri(Dec_, ModRes);
            Absv := Absv shl 1;
            if Bt <> 0 then
              Absv := Absv or 1;
            Dec(Bp);
          end;

          { Sign. See the asymmetry note at the top of this unit: the encoder
            passes ctx_len here, the decoder zdstls[dpos]. Only the second
            context survives in a max_order 1 model, so both agree. }
          ShiftModel(ModSgn, ZdstLs[Dpos], CtxSgn);
          Sgn := DecodeAri(Dec_, ModSgn);

          if Sgn = 0 then
            Coeffs[Dpos] := SmallInt(Absv)
          else
            Coeffs[Dpos] := SmallInt(-Absv);
          Dec(ZdstLs[Dpos]);
        end;
      end;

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

function PjgDecodeGeneric(S: TPjgState; Dec_: TPjgAriDecoder; out Data: TBytes;
  out Len: Integer): Boolean;
var
  BWrt: TPjgMemoryWriter;
  Model: TPjgModelS;
  C: Integer;
  ExhaustBytes: Integer;
  ExhaustSeen: Boolean;
  PostExhaustBytes: Integer;
  DecodeLimit: Cardinal;
  Failed: Boolean;
begin
  Data := nil;
  Len := 0;
  ExhaustBytes := 0;
  ExhaustSeen := False;
  Failed := False;

  { 64 MB limit guards against corrupt streams where the end symbol (256)
    never appears. It has to stay large enough for JPEGs with embedded
    thumbnails or large APP segments - headers of ~2 MB have been seen. The
    caller's decompression-bomb cap tightens it further: no single generic
    field can exceed the total output cap. }
  DecodeLimit := 64 * 1024 * 1024;
  if (S.MaxOutputSize > 0) and (S.MaxOutputSize < DecodeLimit) then
    DecodeLimit := S.MaxOutputSize;

  BWrt := TPjgMemoryWriter.Create;
  Model := TPjgModelS.Create(256 + 1, 256, 1, 255);
  try
    while True do
    begin
      C := DecodeAri(Dec_, Model);

      if Dec_.IsCorrupt then
      begin
        // Fail() returns False so callers can write Result := S.Fail(...);
        // the flag has to be set separately.
        S.Fail('corrupt stream: decoder could not make progress');
        Failed := True;
        Break;
      end;

      { After input exhaustion, tolerate a few more bytes of zero padding
        (legitimate streams need it) but reject sustained output (bombs).
        Record where the input ran out BEFORE measuring the overshoot: the
        C++ used to do this inside the c = 256 branch, so a stream that ran
        out on an ordinary symbol left ExhaustBytes at 0 and measured the
        TOTAL decoded rather than the overshoot, failing any field larger
        than the tolerance. }
      if Dec_.IsExhausted and not ExhaustSeen then
      begin
        ExhaustSeen := True;
        ExhaustBytes := BWrt.NumBytesWritten;
      end;

      if Dec_.IsExhausted and (C <> 256) then
      begin
        PostExhaustBytes := BWrt.NumBytesWritten - ExhaustBytes;
        if PostExhaustBytes > 65536 then
        begin
          S.FailFmt(
            'truncated or malicious stream: input exhausted, decoded %d bytes past end',
            [PostExhaustBytes]);
          Failed := True;
          Break;
        end;
      end;

      if C = 256 then
        Break;

      if Cardinal(BWrt.NumBytesWritten) >= DecodeLimit then
      begin
        S.Fail('corrupt data: decoder exceeded size limit');
        Failed := True;
        Break;
      end;

      BWrt.WriteByte(Byte(C));
      Model.ShiftContext(C);
    end;

    if Failed then
      Exit(False);

    Data := BWrt.GetData;
    Len := BWrt.NumBytesWritten;
  finally
    Model.Free;
    BWrt.Free;
  end;

  Result := True;
end;

function PjgDecodeBit(S: TPjgState; Dec_: TPjgAriDecoder; out Bit: Byte): Boolean;
var
  Model: TPjgModelB;
begin
  Model := TPjgModelB.Create(1, -1, 255);
  try
    Bit := Byte(DecodeAri(Dec_, Model));
  finally
    Model.Free;
  end;
  Result := True;
end;

end.
