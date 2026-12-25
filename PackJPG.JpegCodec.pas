{==============================================================================
  PackJPG.JpegCodec  -  Delphi port of packjpg.cpp, part 6b of 7

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 4439-4913:

    decode_jpeg -> DecodeJpeg   entropy stream -> coefficient planes

  The counterpart, recode_jpeg, follows in the same unit once ported; the two
  drive the block codecs from PackJPG.Huffman across all four scan shapes:

      sequential interleaved      jpegtype = 1, cs_cmpc > 1
      sequential non-interleaved  jpegtype = 1, cs_cmpc = 1
      progressive DC              cs_to = 0     (first scan / successive appr.)
      progressive AC              cs_to > 0     (first scan / successive appr.)

  ---------------------------------------------------------------------------
  ARITHMETIC CODED JPEGS ARE NOT SUPPORTED BY THIS UNIT
  ---------------------------------------------------------------------------
  SOF9 / SOF10 / SOF11 (jpg_arith_coded) need the QM coder from T.81 Annex D,
  about 360 lines of the original that this port does not yet cover. Rather
  than decode them wrongly, DecodeJpeg refuses them with a clear message.
  These are vanishingly rare in practice - essentially no camera or common
  encoder emits them - so the Huffman path covers real-world files. Say the
  word if you want the QM coder folded in.

  ---------------------------------------------------------------------------
  A QUIRK REPRODUCED ON PURPOSE
  ---------------------------------------------------------------------------
  Both sequential branches select the AC decoding tree with the component's
  DC table index:

      jpg_decode_block_seq( huffr, &htrees[0][ cmpnfo[cmp].huffdc ],
                                   &htrees[1][ cmpnfo[cmp].huffdc ], block )

  Note the second argument uses huffdc, not huffac. The table-availability
  check further up does the same thing (htset[1][ cmpnfo[cmp].huffdc ]), so
  the original is at least self consistent, and it works for every JPEG in
  practice because encoders conventionally give a component the same index for
  its DC and AC tables (Y -> 0/0, Cb/Cr -> 1/1). A file that used, say,
  huffdc = 0 with huffac = 1 would decode with the wrong AC table here. Fixing
  it would change output for such a file and break bit-exactness with every
  existing packJPG build, so it is left as is and flagged instead.
 ==============================================================================}
unit PackJPG.JpegCodec;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.State, PackJPG.Huffman;

{ Decodes the entropy coded data in HuffData into the coefficient planes.
  Requires ReadJpeg to have run first. }
function DecodeJpeg(S: TPjgState): Boolean;

{ Rebuilds the entropy coded data from the coefficient planes, along with the
  scan start offsets (ScnP) and restart marker offsets (RstP) that MergeJpeg
  needs. The exact inverse of DecodeJpeg. }
function RecodeJpeg(S: TPjgState): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.JpegHeader;

function DecodeJpeg(S: TPjgState): Boolean;
var
  HuffR: TPjgBitReader;
  AType: Byte;
  Len, HPos: Cardinal;
  LastDc: array[0..3] of Integer;
  Block: array[0..63] of SmallInt;
  PEobrun, Eobrun, Rstw: Integer;
  Cmp, BPos, Dpos: Integer;
  Mcu, Sub, Csc: Integer;
  Eob, Sta: Integer;
  Ok: Boolean;
  DcTree, AcTree: PHuffTree;
  MaxEobrun: Word;

  // The C++ writes (short)( (unsigned int)value << cs_sal ). Shifting through
  // a Cardinal then truncating reproduces it exactly, including the overflow
  // wrap that a signed shift would trap on with $Q+.
  function ShlSal(V: Integer): SmallInt;
  begin
    Result := SmallInt(Cardinal(V) shl S.CsSal);
  end;

begin
  { Arithmetic coding needs the QM coder, which is not part of this port.
    Refuse rather than produce garbage - see the unit header. }
  if S.JpgArithCoded then
    Exit(S.Fail('arithmetic coded JPEG (SOF9/SOF10/SOF11) is not supported ' +
      'by this build'));

  AType := $00;
  Len := 0;
  HPos := 0;
  Eob := 0;
  Sta := 0;
  Mcu := 0;
  Sub := 0;
  Csc := 0;
  Dpos := 0;
  Cmp := 0;
  Ok := True;

  // Open the huffman coded image data for bitwise reading.
  HuffR := TPjgBitReader.Create(@S.HuffData[0], S.Hufs);
  try
    // Preset the count of scans.
    S.ScnC := 0;

    // JPEG decompression loop.
    while True do
    begin
      // Seek till start-of-scan, parsing only DHT, DRI and SOS.
      AType := $00;
      while AType <> $DA do
      begin
        if Integer(HPos) + 4 > S.Hdrs then
          Break;
        AType := S.HdrData[HPos + 1];
        Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));
        if (AType = $C4) or (AType = $DA) or (AType = $DD) then
          if not ParseJfif(S, AType, Len, @S.HdrData[HPos]) then
            Exit(False);
        Inc(HPos, Len);
      end;

      // Get out if the last marker segment type was not SOS.
      if AType <> $DA then
        Break;

      // Check that the huffman tables needed by this scan are available.
      for Csc := 0 to S.CsCmpC - 1 do
      begin
        Cmp := S.CsCmp[Csc];
        if (((S.JpegType = 1) or (((S.CsCmpC > 1) or (S.CsTo = 0)) and (S.CsSah = 0))) and
             (S.HTSet[0][S.CmpNfo[Cmp].HuffDC] = 0)) or
           ((S.JpegType = 1) and (S.HTSet[1][S.CmpNfo[Cmp].HuffDC] = 0)) or
           ((S.CsCmpC = 1) and (S.CsTo > 0) and (S.CsSah = 0) and
             (S.HTSet[1][S.CmpNfo[Cmp].HuffAC] = 0)) then
          Exit(S.FailFmt('huffman table missing in scan%d', [S.ScnC]));
      end;

      // Initial variables for decoding.
      Cmp := S.CsCmp[0];
      Csc := 0;
      Mcu := 0;
      Sub := 0;
      Dpos := 0;

      // JPEG imagedata decoding routines.
      while True do
      begin
        // (Re)set the last DCs for differential coding.
        LastDc[0] := 0;
        LastDc[1] := 0;
        LastDc[2] := 0;
        LastDc[3] := 0;

        Eob := 0;
        Sta := 0;
        Eobrun := 0;
        PEobrun := 0;
        Rstw := S.RstI;

        // See the unit header: the AC tree is selected with HuffDC.
        DcTree := @S.HTrees[0][S.CmpNfo[Cmp].HuffDC];
        AcTree := @S.HTrees[1][S.CmpNfo[Cmp].HuffDC];

        if S.CsCmpC > 1 then
        begin
          // --- interleaved data ---
          if S.JpegType = 1 then
          begin
            // sequential interleaved decoding
            while Sta = 0 do
            begin
              DcTree := @S.HTrees[0][S.CmpNfo[Cmp].HuffDC];
              AcTree := @S.HTrees[1][S.CmpNfo[Cmp].HuffDC];
              Eob := DecodeBlockSeq(HuffR, DcTree, AcTree, PSmallIntArray(@Block[0]));
              // Check for non optimal coding.
              if (Eob > 1) and (Block[Eob - 1] = 0) then
              begin
                S.ErrorMessage := 'reconstruction of inefficient coding not supported';
                S.ErrorLevel := 1;
              end;
              Inc(Block[0], LastDc[Cmp]);
              LastDc[Cmp] := Block[0];
              for BPos := 0 to Eob - 1 do
                S.CollData[Cmp, BPos][Dpos] := Block[BPos];
              if Eob < 0 then
                Sta := -1
              else
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end
          else if S.CsSah = 0 then
          begin
            // progressive DC, first scan, interleaved
            while Sta = 0 do
            begin
              DcTree := @S.HTrees[0][S.CmpNfo[Cmp].HuffDC];
              Sta := DecodeDcPrgFs(HuffR, DcTree, PSmallIntArray(@Block[0]));
              S.CollData[Cmp, 0][Dpos] := SmallInt(Block[0] + LastDc[Cmp]);
              LastDc[Cmp] := S.CollData[Cmp, 0][Dpos];
              S.CollData[Cmp, 0][Dpos] := ShlSal(S.CollData[Cmp, 0][Dpos]);
              if Sta <> -1 then
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end
          else
          begin
            // progressive DC, successive approximation, interleaved
            while Sta = 0 do
            begin
              Sta := DecodeDcPrgSa(HuffR, PSmallIntArray(@Block[0]));
              S.CollData[Cmp, 0][Dpos] :=
                SmallInt(S.CollData[Cmp, 0][Dpos] + ShlSal(Block[0]));
              if Sta <> -1 then
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end;
        end
        else
        begin
          // --- non interleaved data ---
          if S.JpegType = 1 then
          begin
            // sequential non interleaved decoding
            while Sta = 0 do
            begin
              Eob := DecodeBlockSeq(HuffR, DcTree, AcTree, PSmallIntArray(@Block[0]));
              if (Eob > 1) and (Block[Eob - 1] = 0) then
              begin
                S.ErrorMessage := 'reconstruction of inefficient coding not supported';
                S.ErrorLevel := 1;
              end;
              Inc(Block[0], LastDc[Cmp]);
              LastDc[Cmp] := Block[0];
              for BPos := 0 to Eob - 1 do
                S.CollData[Cmp, BPos][Dpos] := Block[BPos];
              if Eob < 0 then
                Sta := -1
              else
                Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
            end;
          end
          else if S.CsTo = 0 then
          begin
            if S.CsSah = 0 then
            begin
              // progressive DC, first scan
              while Sta = 0 do
              begin
                Sta := DecodeDcPrgFs(HuffR, DcTree, PSmallIntArray(@Block[0]));
                S.CollData[Cmp, 0][Dpos] := SmallInt(Block[0] + LastDc[Cmp]);
                LastDc[Cmp] := S.CollData[Cmp, 0][Dpos];
                S.CollData[Cmp, 0][Dpos] := ShlSal(S.CollData[Cmp, 0][Dpos]);
                if Sta <> -1 then
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end
            else
            begin
              // progressive DC, successive approximation
              while Sta = 0 do
              begin
                Sta := DecodeDcPrgSa(HuffR, PSmallIntArray(@Block[0]));
                S.CollData[Cmp, 0][Dpos] :=
                  SmallInt(S.CollData[Cmp, 0][Dpos] + ShlSal(Block[0]));
                if Sta <> -1 then
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end;
          end
          else
          begin
            MaxEobrun := S.HCodes[1][S.CmpNfo[Cmp].HuffAC].MaxEobrun;
            if S.CsSah = 0 then
            begin
              // progressive AC, first scan
              while Sta = 0 do
              begin
                if Eobrun = 0 then
                begin
                  Eob := DecodeAcPrgFs(HuffR, @S.HTrees[1][S.CmpNfo[Cmp].HuffAC],
                    PSmallIntArray(@Block[0]), Eobrun, S.CsFrom, S.CsTo);
                  if Eobrun > 0 then
                  begin
                    if (Eob = S.CsFrom) and (PEobrun > 0) and
                       (PEobrun < Integer(MaxEobrun) - 1) then
                    begin
                      S.ErrorMessage := 'reconstruction of inefficient coding not supported';
                      S.ErrorLevel := 1;
                    end;
                    PEobrun := Eobrun;
                    Dec(Eobrun);
                  end
                  else
                    PEobrun := 0;
                  for BPos := S.CsFrom to Eob - 1 do
                    S.CollData[Cmp, BPos][Dpos] := ShlSal(Block[BPos]);
                end
                else
                  Dec(Eobrun);

                if Eob < 0 then
                  Sta := -1
                else
                  Sta := SkipEobrun(S, Cmp, Dpos, Rstw, Eobrun);
                if Sta = 0 then
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end
            else
            begin
              // progressive AC, successive approximation
              while Sta = 0 do
              begin
                for BPos := S.CsFrom to S.CsTo do
                  Block[BPos] := S.CollData[Cmp, BPos][Dpos];

                if Eobrun = 0 then
                begin
                  Eob := DecodeAcPrgSa(HuffR, @S.HTrees[1][S.CmpNfo[Cmp].HuffAC],
                    PSmallIntArray(@Block[0]), Eobrun, S.CsFrom, S.CsTo);
                  if Eobrun > 0 then
                  begin
                    if (Eob = S.CsFrom) and (PEobrun > 0) and
                       (PEobrun < Integer(MaxEobrun) - 1) then
                    begin
                      S.ErrorMessage := 'reconstruction of inefficient coding not supported';
                      S.ErrorLevel := 1;
                    end;
                    PEobrun := Eobrun;
                    Dec(Eobrun);
                  end
                  else
                    PEobrun := 0;
                end
                else
                begin
                  Eob := DecodeEobrunSa(HuffR, PSmallIntArray(@Block[0]),
                    Eobrun, S.CsFrom, S.CsTo);
                  Dec(Eobrun);
                end;

                for BPos := S.CsFrom to S.CsTo do
                  S.CollData[Cmp, BPos][Dpos] :=
                    SmallInt(S.CollData[Cmp, BPos][Dpos] + ShlSal(Block[BPos]));

                if Eob < 0 then
                  Sta := -1
                else
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end;
          end;
        end;

        // Pad bit handling: the first scan decides it, later scans must agree.
        if S.PadBit <> -1 then
        begin
          if S.PadBit <> ShortInt(HuffR.Unpad(Byte(S.PadBit))) then
          begin
            S.ErrorMessage := 'inconsistent use of padbits';
            S.PadBit := 1;
            S.ErrorLevel := 1;
          end;
        end
        else
          S.PadBit := ShortInt(HuffR.Unpad(Byte(S.PadBit)));

        if Sta = -1 then
        begin
          // Status -1 means error.
          if S.CsCmpC > 1 then
            Ok := S.FailFmt('decode error in scan%d / mcu%d - malformed JPEG ' +
              'bitstream (verify with: djpeg -strict)', [S.ScnC, Mcu])
          else
            Ok := S.FailFmt('decode error in scan%d / mcu%d - malformed JPEG ' +
              'bitstream (verify with: djpeg -strict)', [S.ScnC, Dpos]);
          Exit(False);
        end
        else if Sta = 2 then
        begin
          // Status 2 means done.
          Inc(S.ScnC);
          Break;
        end;
      end;
    end;

    if HuffR.Peof > 0 then
    begin
      S.ErrorMessage := 'coded image data truncated / too short';
      S.ErrorLevel := 1;
    end;
    if not HuffR.Eof then
    begin
      S.ErrorMessage := 'surplus data found after coded image data';
      S.ErrorLevel := 1;
    end;
  finally
    HuffR.Free;
  end;

  Result := Ok;
end;

{==============================================================================
  RecodeJpeg

  Note the Huffman table indices: the encoder selects the AC table with
  HuffAC (hcodes[1][cmpnfo[cmp].huffac]), while DecodeJpeg selects the AC tree
  with HuffDC. See the unit header - the decode side is the odd one out, and
  both are reproduced as they are so that output stays bit exact.
 ==============================================================================}

// Arithmetic shift right. Delphi's shr on Integer is a LOGICAL shift, so a
// negative coefficient would come back as a huge positive value. C++ uses an
// arithmetic shift here (>> on a sign-extended int), which this reproduces.
function Sar(V, N: Integer): Integer; inline;
begin
  if V < 0 then
    Result := not ((not V) shr N)
  else
    Result := V shr N;
end;

function RecodeJpeg(S: TPjgState): Boolean;
var
  HuffW: TPjgBitWriter;
  Storw: TBitStore;
  AType: Byte;
  Len, HPos: Cardinal;
  LastDc: array[0..3] of Integer;
  Block: array[0..63] of SmallInt;
  Eobrun, Rstw: Integer;
  Cmp, BPos, Dpos: Integer;
  Mcu, Sub, Csc: Integer;
  Eob, Sta, Tmp: Integer;
  RstNeeded: Integer;
  DcTbl, AcTbl: PHuffCodes;
  Ok: Boolean;
begin
  if S.JpgArithCoded then
    Exit(S.Fail('arithmetic coded JPEG (SOF9/SOF10/SOF11) is not supported ' +
      'by this build'));

  AType := $00;
  Len := 0;
  HPos := 0;
  Eob := 0;
  Sta := 0;
  Mcu := 0;
  Sub := 0;
  Csc := 0;
  Dpos := 0;
  Cmp := 0;
  Tmp := 0;
  Ok := True;

  Storw.Data := nil;
  Storw.Count := 0;

  // The pad bit decided during decoding fills the last partial byte of each
  // scan, which is what makes the round trip lossless.
  HuffW := TPjgBitWriter.Create(Byte(S.PadBit), S.Hufs);
  try
    S.ScnC := 0;
    S.RstC := 0;

    while True do
    begin
      // Seek till start-of-scan, parsing only DHT, DRI and SOS.
      AType := $00;
      while AType <> $DA do
      begin
        if Integer(HPos) + 4 > S.Hdrs then
          Break;
        AType := S.HdrData[HPos + 1];
        Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));
        if (AType = $C4) or (AType = $DA) or (AType = $DD) then
        begin
          if not ParseJfif(S, AType, Len, @S.HdrData[HPos]) then
            Exit(False);
          Inc(HPos, Len);
        end
        else
          Inc(HPos, Len);
      end;

      if AType <> $DA then
        Break;

      // Room for this scan's start offset plus the final bound.
      if Length(S.ScnP) < S.ScnC + 2 then
        SetLength(S.ScnP, S.ScnC + 2);

      // Worst case number of restart markers this scan can produce.
      if S.RstI > 0 then
      begin
        if S.CsCmpC > 1 then
          RstNeeded := S.RstC + (S.McuC div S.RstI)
        else
          RstNeeded := S.RstC + (S.CmpNfo[S.CsCmp[0]].BC div S.RstI);
        if Length(S.RstP) < RstNeeded + 1 then
          SetLength(S.RstP, RstNeeded + 1);
      end;

      Cmp := S.CsCmp[0];
      Csc := 0;
      Mcu := 0;
      Sub := 0;
      Dpos := 0;

      S.ScnP[S.ScnC] := HuffW.NumBytesWritten;

      while True do
      begin
        LastDc[0] := 0;
        LastDc[1] := 0;
        LastDc[2] := 0;
        LastDc[3] := 0;
        Sta := 0;
        Eobrun := 0;
        Rstw := S.RstI;

        if S.CsCmpC > 1 then
        begin
          // --- interleaved data ---
          if S.JpegType = 1 then
          begin
            // sequential interleaved encoding
            while Sta = 0 do
            begin
              for BPos := 0 to 63 do
                Block[BPos] := S.CollData[Cmp, BPos][Dpos];
              // differential coding for DC
              Block[0] := SmallInt(Block[0] - LastDc[Cmp]);
              LastDc[Cmp] := S.CollData[Cmp, 0][Dpos];
              DcTbl := @S.HCodes[0][S.CmpNfo[Cmp].HuffDC];
              AcTbl := @S.HCodes[1][S.CmpNfo[Cmp].HuffAC];
              Eob := EncodeBlockSeq(HuffW, DcTbl, AcTbl, PSmallIntArray(@Block[0]));
              if Eob < 0 then
                Sta := -1
              else
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end
          else if S.CsSah = 0 then
          begin
            while Sta = 0 do
            begin
              Tmp := Sar(S.CollData[Cmp, 0][Dpos], S.CsSal);
              Block[0] := SmallInt(Tmp - LastDc[Cmp]);
              LastDc[Cmp] := Tmp;
              DcTbl := @S.HCodes[0][S.CmpNfo[Cmp].HuffDC];
              Sta := EncodeDcPrgFs(HuffW, DcTbl, PSmallIntArray(@Block[0]));
              if Sta <> -1 then
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end
          else
          begin
            while Sta = 0 do
            begin
              Block[0] := SmallInt(BitN(Byte(S.CollData[Cmp, 0][Dpos] shr S.CsSal), 0));
              Sta := EncodeDcPrgSa(HuffW, PSmallIntArray(@Block[0]));
              if Sta <> -1 then
                Sta := NextMcuPos(S, Mcu, Cmp, Csc, Sub, Dpos, Rstw);
            end;
          end;
        end
        else
        begin
          // --- non interleaved data ---
          if S.JpegType = 1 then
          begin
            while Sta = 0 do
            begin
              for BPos := 0 to 63 do
                Block[BPos] := S.CollData[Cmp, BPos][Dpos];
              Block[0] := SmallInt(Block[0] - LastDc[Cmp]);
              LastDc[Cmp] := S.CollData[Cmp, 0][Dpos];
              DcTbl := @S.HCodes[0][S.CmpNfo[Cmp].HuffDC];
              AcTbl := @S.HCodes[1][S.CmpNfo[Cmp].HuffAC];
              Eob := EncodeBlockSeq(HuffW, DcTbl, AcTbl, PSmallIntArray(@Block[0]));
              if Eob < 0 then
                Sta := -1
              else
                Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
            end;
          end
          else if S.CsTo = 0 then
          begin
            if S.CsSah = 0 then
            begin
              while Sta = 0 do
              begin
                Tmp := Sar(S.CollData[Cmp, 0][Dpos], S.CsSal);
                Block[0] := SmallInt(Tmp - LastDc[Cmp]);
                LastDc[Cmp] := Tmp;
                DcTbl := @S.HCodes[0][S.CmpNfo[Cmp].HuffDC];
                Sta := EncodeDcPrgFs(HuffW, DcTbl, PSmallIntArray(@Block[0]));
                if Sta <> -1 then
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end
            else
            begin
              while Sta = 0 do
              begin
                Block[0] := SmallInt(BitN(Byte(S.CollData[Cmp, 0][Dpos] shr S.CsSal), 0));
                Sta := EncodeDcPrgSa(HuffW, PSmallIntArray(@Block[0]));
                if Sta <> -1 then
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
            end;
          end
          else
          begin
            AcTbl := @S.HCodes[1][S.CmpNfo[Cmp].HuffAC];
            if S.CsSah = 0 then
            begin
              while Sta = 0 do
              begin
                for BPos := S.CsFrom to S.CsTo do
                  Block[BPos] := SmallInt(FDiv2(S.CollData[Cmp, BPos][Dpos], S.CsSal));
                AcTbl := @S.HCodes[1][S.CmpNfo[Cmp].HuffAC];
                Eob := EncodeAcPrgFs(HuffW, AcTbl, PSmallIntArray(@Block[0]),
                  Eobrun, S.CsFrom, S.CsTo);
                if Eob < 0 then
                  Sta := -1
                else
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
              EncodeEobrun(HuffW, @S.HCodes[1][S.CmpNfo[Cmp].HuffAC], Eobrun);
            end
            else
            begin
              while Sta = 0 do
              begin
                for BPos := S.CsFrom to S.CsTo do
                  Block[BPos] := SmallInt(FDiv2(S.CollData[Cmp, BPos][Dpos], S.CsSal));
                AcTbl := @S.HCodes[1][S.CmpNfo[Cmp].HuffAC];
                Eob := EncodeAcPrgSa(HuffW, Storw, AcTbl, PSmallIntArray(@Block[0]),
                  Eobrun, S.CsFrom, S.CsTo);
                if Eob < 0 then
                  Sta := -1
                else
                  Sta := NextMcuPosN(S, Cmp, Dpos, Rstw);
              end;
              EncodeEobrun(HuffW, @S.HCodes[1][S.CmpNfo[Cmp].HuffAC], Eobrun);
              EncodeCrBits(HuffW, Storw);
            end;
          end;
        end;

        // Pad the huffman writer to a byte boundary.
        HuffW.Pad;

        if Sta = -1 then
        begin
          if S.CsCmpC > 1 then
            Ok := S.FailFmt('encode error in scan%d / mcu%d', [S.ScnC, Mcu])
          else
            Ok := S.FailFmt('encode error in scan%d / mcu%d', [S.ScnC, Dpos]);
          Exit(False);
        end
        else if Sta = 2 then
        begin
          Inc(S.ScnC);
          Break;
        end
        else if Sta = 1 then
        begin
          // Restart: record where the marker was removed and stay in the loop.
          if S.RstI > 0 then
          begin
            if Length(S.RstP) < S.RstC + 1 then
              SetLength(S.RstP, S.RstC + 16);
            S.RstP[S.RstC] := HuffW.NumBytesWritten - 1;
            Inc(S.RstC);
          end;
        end;
      end;
    end;

    // Get the data into HuffData.
    S.HuffData := HuffW.GetBytes;
    S.Hufs := HuffW.NumBytesWritten;
  finally
    HuffW.Free;
  end;

  // Store the last scan and restart positions.
  if Length(S.ScnP) < S.ScnC + 1 then
    SetLength(S.ScnP, S.ScnC + 1);
  S.ScnP[S.ScnC] := S.Hufs;
  if S.RstP <> nil then
  begin
    if Length(S.RstP) < S.RstC + 1 then
      SetLength(S.RstP, S.RstC + 1);
    S.RstP[S.RstC] := S.Hufs;
  end;

  Result := Ok;
end;

end.
