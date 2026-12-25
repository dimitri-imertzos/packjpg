{==============================================================================
  PackJPG.JpegHeader  -  Delphi port of packjpg.cpp, part 3 of 5

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 6136-6640: JFIF marker segment parsing, image
  geometry setup and header rebuilding.

    jpg_setup_imginfo  -> SetupImgInfo
    jpg_parse_jfif     -> ParseJfif
    jpg_rebuild_header -> RebuildHeader

  This is the file's attack surface: every byte here comes straight from an
  untrusted JPEG. All of the original's bounds checks are carried over intact
  and are marked where they matter, including the upstream Fix #32 (a
  malformed component can name quantization table 255 while only 4 exist).

  Floating point note
    The C++ computes the MCU counts with single precision division and the
    non-interleaved counts with a double precision expression. That mix is
    reproduced exactly rather than tidied up: rounding at a ceil() boundary
    decides a block count, and a block count that differs by one from the
    encoder's would desynchronise the whole coefficient stream.
 ==============================================================================}
unit PackJPG.JpegHeader;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$Pointermath on}

interface

uses
  {$IFDEF FPC}SysUtils, Math{$ELSE}System.SysUtils, System.Math{$ENDIF},
  PackJPG.BitOps, PackJPG.State;

{ Walks the collected header data, parses every segment except DHT/DRI/SOS,
  then derives all image geometry and allocates the working buffers. }
function SetupImgInfo(S: TPjgState): Boolean;

{ Parses one JFIF marker segment. Type is the marker byte, Len the full
  segment length including the two length bytes, Segment points at the FF. }
function ParseJfif(S: TPjgState; AType: Byte; Len: Cardinal; Segment: PByte): Boolean;

{ Rebuilds HdrData keeping only the segments needed to reconstruct the JPEG. }
function RebuildHeader(S: TPjgState): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.Huffman;

{==============================================================================
  SetupImgInfo
 ==============================================================================}

function SetupImgInfo(S: TPjgState): Boolean;
var
  AType: Byte;
  Len, HPos: Cardinal;
  Cmp, I: Integer;
  F, FA, FB: Single;
  DA, DB: Double;
begin
  AType := $00;
  HPos := 0;

  // Header parser loop.
  while Integer(HPos) + 4 <= S.Hdrs do
  begin
    AType := S.HdrData[HPos + 1];
    Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));
    // Do not parse DHT, SOS and DRI here.
    if (AType <> $DA) and (AType <> $C4) and (AType <> $DD) then
      if not ParseJfif(S, AType, Len, @S.HdrData[HPos]) then
        Exit(False);
    Inc(HPos, Len);
  end;

  // Check if the information is complete.
  if S.CmpC = 0 then
    Exit(S.Fail('header contains incomplete information'));

  for Cmp := 0 to S.CmpC - 1 do
    if (S.CmpNfo[Cmp].SFV = 0) or
       (S.CmpNfo[Cmp].SFH = 0) or
       (S.CmpNfo[Cmp].QTable = nil) or
       (S.CmpNfo[Cmp].QTable[0] = 0) or
       (S.JpegType = JPEGTYPE_UNKNOWN) then
      Exit(S.Fail('header information is incomplete'));

  // Do all remaining component info calculations.
  for Cmp := 0 to S.CmpC - 1 do
  begin
    if S.CmpNfo[Cmp].SFH > S.SFHM then S.SFHM := S.CmpNfo[Cmp].SFH;
    if S.CmpNfo[Cmp].SFV > S.SFVM then S.SFVM := S.CmpNfo[Cmp].SFV;
  end;

  // Single precision, matching the C++ (float)/(float) division exactly -
  // assigning through a Single forces the same rounding before ceil().
  FA := S.ImgHeight;
  FB := 8 * S.SFHM;
  F := FA / FB;
  S.McuV := Ceil(F);
  FA := S.ImgWidth;
  FB := 8 * S.SFVM;
  F := FA / FB;
  S.McuH := Ceil(F);
  S.McuC := S.McuV * S.McuH;

  for Cmp := 0 to S.CmpC - 1 do
  begin
    S.CmpNfo[Cmp].MBS := S.CmpNfo[Cmp].SFV * S.CmpNfo[Cmp].SFH;
    S.CmpNfo[Cmp].BCV := S.McuV * S.CmpNfo[Cmp].SFH;
    S.CmpNfo[Cmp].BCH := S.McuH * S.CmpNfo[Cmp].SFV;
    S.CmpNfo[Cmp].BC := S.CmpNfo[Cmp].BCV * S.CmpNfo[Cmp].BCH;
    // Double precision here, because the C++ divides by 8.0 (a double).
    DA := S.ImgHeight;
    DB := S.CmpNfo[Cmp].SFH;
    S.CmpNfo[Cmp].NCV := Ceil(DA * (DB / (8.0 * S.SFHM)));
    DA := S.ImgWidth;
    DB := S.CmpNfo[Cmp].SFV;
    S.CmpNfo[Cmp].NCH := Ceil(DA * (DB / (8.0 * S.SFVM)));
    S.CmpNfo[Cmp].NC := S.CmpNfo[Cmp].NCV * S.CmpNfo[Cmp].NCH;
  end;

  // Decide the components' statistical ids.
  if S.CmpC <= 3 then
    for Cmp := 0 to S.CmpC - 1 do
      S.CmpNfo[Cmp].SID := Cmp
  else
    for Cmp := 0 to S.CmpC - 1 do
      S.CmpNfo[Cmp].SID := 0;

  // Allocate memory for further operations. The C++ calloc/NULL checks are
  // gone: SetLength raises EOutOfMemory instead of returning nil, and the
  // buffers are owned by the state object.
  for Cmp := 0 to S.CmpC - 1 do
  begin
    S.AllocCollData(Cmp, S.CmpNfo[Cmp].BC);

    SetLength(S.ZdstData[Cmp], S.CmpNfo[Cmp].BC);
    SetLength(S.EobxHigh[Cmp], S.CmpNfo[Cmp].BC);
    SetLength(S.EobyHigh[Cmp], S.CmpNfo[Cmp].BC);
    SetLength(S.ZdstXLow[Cmp], S.CmpNfo[Cmp].BC);
    SetLength(S.ZdstYLow[Cmp], S.CmpNfo[Cmp].BC);
    if S.CmpNfo[Cmp].BC > 0 then
    begin
      FillChar(S.ZdstData[Cmp][0], S.CmpNfo[Cmp].BC, 0);
      FillChar(S.EobxHigh[Cmp][0], S.CmpNfo[Cmp].BC, 0);
      FillChar(S.EobyHigh[Cmp][0], S.CmpNfo[Cmp].BC, 0);
      FillChar(S.ZdstXLow[Cmp][0], S.CmpNfo[Cmp].BC, 0);
      FillChar(S.ZdstYLow[Cmp][0], S.CmpNfo[Cmp].BC, 0);
    end;
  end;

  // Also decide the automatic settings here. The last row of CONF_SETS is
  // {0,0,0}, which terminates the search for any block count.
  if S.AutoSet then
    for Cmp := 0 to S.CmpC - 1 do
    begin
      I := 0;
      while (I < High(CONF_SETS)) and
            (CONF_SETS[I][S.CmpNfo[Cmp].SID] > Cardinal(S.CmpNfo[Cmp].BC)) do
        Inc(I);
      S.SegmCnt[Cmp] := CONF_SEGM[I][S.CmpNfo[Cmp].SID];
      S.NoisTrs[Cmp] := CONF_NTRS[I][S.CmpNfo[Cmp].SID];
    end;

  Result := True;
end;

{==============================================================================
  ParseJfif
 ==============================================================================}

function ParseJfif(S: TPjgState; AType: Byte; Len: Cardinal; Segment: PByte): Boolean;
var
  HPos: Cardinal;
  LVal, RVal, Skip, Cmp, I: Integer;
  P: Cardinal;
  TC, TB, QTableId: Integer;
begin
  HPos := 4; // current position in segment, start after the segment header

  case AType of

    $C4: // DHT segment
      begin
        // Build huffman trees and codes.
        while HPos < Len do
        begin
          LVal := LBits(Segment[HPos], 4);
          RVal := RBits(Segment[HPos], 4);
          if (LVal < 0) or (LVal >= 2) or (RVal < 0) or (RVal >= 4) then
            Break;

          Inc(HPos);
          // Need at least 16 bytes for the count table.
          if HPos + 16 > Len then
            Break;
          Skip := 16;
          for I := 0 to 15 do
            Inc(Skip, Integer(Segment[HPos + Cardinal(I)]));
          // Need count table plus all code bytes to be within the segment.
          if HPos + Cardinal(Skip) > Len then
            Break;
          BuildHuffCodes(@Segment[HPos + 0], @Segment[HPos + 16],
            @S.HCodes[LVal][RVal], @S.HTrees[LVal][RVal]);
          S.HTSet[LVal][RVal] := 1;
          Inc(HPos, Cardinal(Skip));
        end;

        if HPos <> Len then
          Exit(S.Fail('size mismatch in dht marker'));
        Result := True;
      end;

    $DB: // DQT segment
      begin
        // Copy the quantization tables to internal memory.
        while HPos < Len do
        begin
          LVal := LBits(Segment[HPos], 4);
          RVal := RBits(Segment[HPos], 4);
          if (LVal < 0) or (LVal >= 2) then Break;
          if (RVal < 0) or (RVal >= 4) then Break;
          Inc(HPos);
          if LVal = 0 then
          begin
            // 8 bit precision
            if HPos + 64 > Len then Break;
            for I := 0 to 63 do
            begin
              S.QTables[RVal][I] := Word(Segment[HPos + Cardinal(I)]);
              if S.QTables[RVal][I] = 0 then Break;
            end;
            Inc(HPos, 64);
          end
          else
          begin
            // 16 bit precision
            if HPos + 128 > Len then Break;
            for I := 0 to 63 do
            begin
              S.QTables[RVal][I] := Word(B_SHORT(Segment[HPos + Cardinal(2 * I)],
                Segment[HPos + Cardinal(2 * I) + 1]));
              if S.QTables[RVal][I] = 0 then Break;
            end;
            Inc(HPos, 128);
          end;
        end;

        if HPos <> Len then
          Exit(S.Fail('size mismatch in dqt marker'));
        Result := True;
      end;

    $DD: // DRI segment
      begin
        // Define the restart interval.
        if HPos + 2 > Len then
          Exit(True); // malformed but non-fatal
        S.RstI := B_SHORT(Segment[HPos], Segment[HPos + 1]);
        Result := True;
      end;

    $DA: // SOS segment
      begin
        // Need a component count byte, 2 bytes per component and 3 spectral
        // bytes.
        if HPos + 1 > Len then
          Exit(S.Fail('truncated sos segment'));

        // Prepare the next scan.
        S.CsCmpC := Segment[HPos];
        if S.CsCmpC > S.CmpC then
          Exit(S.FailFmt('%d components in scan, only %d are allowed',
            [S.CsCmpC, S.CmpC]));
        Inc(HPos);
        if HPos + Cardinal(S.CsCmpC * 2) + 3 > Len then
          Exit(S.Fail('truncated sos segment'));

        for I := 0 to S.CsCmpC - 1 do
        begin
          { The C++ loop tests segment[hpos] != cmpnfo[cmp].jid before it tests
            cmp < cmpc, so it reads one element past the array on the last
            iteration. The bounds test is done first here; the outcome is
            identical, because either way the loop ends with cmp = cmpc and the
            component-id error fires. }
          Cmp := 0;
          while (Cmp < S.CmpC) and (Segment[HPos] <> Byte(S.CmpNfo[Cmp].JID)) do
            Inc(Cmp);
          if Cmp = S.CmpC then
            Exit(S.Fail('component id mismatch in start-of-scan'));

          S.CsCmp[I] := Cmp;
          S.CmpNfo[Cmp].HuffDC := LBits(Segment[HPos + 1], 4);
          S.CmpNfo[Cmp].HuffAC := RBits(Segment[HPos + 1], 4);
          if (S.CmpNfo[Cmp].HuffDC < 0) or (S.CmpNfo[Cmp].HuffDC >= 4) or
             (S.CmpNfo[Cmp].HuffAC < 0) or (S.CmpNfo[Cmp].HuffAC >= 4) then
            Exit(S.Fail('huffman table number mismatch'));
          Inc(HPos, 2);
        end;

        if HPos + 3 > Len then
          Exit(S.Fail('truncated sos segment'));

        S.CsFrom := Segment[HPos + 0];
        S.CsTo := Segment[HPos + 1];
        S.CsSah := LBits(Segment[HPos + 2], 4);
        S.CsSal := RBits(Segment[HPos + 2], 4);
        // Check for errors.
        if (S.CsFrom > S.CsTo) or (S.CsFrom > 63) or (S.CsTo > 63) then
          Exit(S.Fail('spectral selection parameter out of range'));
        if (S.CsSah >= 12) or (S.CsSal >= 12) then
          Exit(S.Fail('successive approximation parameter out of range'));
        Result := True;
      end;

    // SOF0 baseline DCT, SOF1 extended sequential, SOF2 progressive,
    // SOF9 arithmetic extended sequential, SOF10 arithmetic progressive.
    $C0, $C1, $C2, $C9, $CA:
      begin
        // Set the JPEG coding type.
        if (AType = $C2) or (AType = $CA) then
          S.JpegType := JPEGTYPE_PROGRESSIVE
        else
          S.JpegType := JPEGTYPE_SEQUENTIAL;

        { Re-derived here rather than only in ReadJpeg, so that the
          SetupImgInfo call over reconstructed header data during
          decompression recovers it too. HdrData round-trips the original SOF
          byte losslessly, so no separate PJG sub-marker is needed. }
        if (AType = $C9) or (AType = $CA) then
          S.JpgArithCoded := True;

        // Need precision(1) + height(2) + width(2) + cmpc(1) = 6 bytes.
        if HPos + 6 > Len then
          Exit(S.Fail('truncated sof segment'));

        // Check data precision, only 8 bit is allowed.
        LVal := Segment[HPos];
        if LVal <> 8 then
          Exit(S.FailFmt('%d bit data precision is not supported', [LVal]));

        // Image size, height and component count.
        S.ImgHeight := B_SHORT(Segment[HPos + 1], Segment[HPos + 2]);
        S.ImgWidth := B_SHORT(Segment[HPos + 3], Segment[HPos + 4]);
        S.CmpC := Segment[HPos + 5];
        if (S.ImgWidth = 0) or (S.ImgHeight = 0) then
          Exit(S.FailFmt('resolution is %dx%d, possible malformed JPEG',
            [S.ImgWidth, S.ImgHeight]));
        if S.CmpC > 4 then
          Exit(S.FailFmt('image has %d components, max 4 are supported', [S.CmpC]));

        Inc(HPos, 6);
        // Need 3 bytes per component.
        if HPos + Cardinal(S.CmpC * 3) > Len then
          Exit(S.Fail('truncated sof component data'));

        // Components contained in the image.
        for Cmp := 0 to S.CmpC - 1 do
        begin
          S.CmpNfo[Cmp].JID := Segment[HPos];
          S.CmpNfo[Cmp].SFV := LBits(Segment[HPos + 1], 4);
          S.CmpNfo[Cmp].SFH := RBits(Segment[HPos + 1], 4);
          { Fix #32: validate the table id before indexing QTables[4][64]. A
            malformed JPEG can put any byte here, and anything >= 4 overflows. }
          QTableId := Segment[HPos + 2];
          if QTableId >= 4 then
            Exit(S.FailFmt('invalid quantization table id %d in component %d',
              [QTableId, Cmp]));
          S.CmpNfo[Cmp].QTable := @S.QTables[QTableId][0];
          Inc(HPos, 3);
        end;

        Result := True;
      end;

    $C3: // SOF3: lossless sequential
      Result := S.Fail('sof3 marker found, image is coded lossless');

    $C5: // SOF5: differential sequential DCT
      Result := S.Fail('sof5 marker found, image is coded diff. sequential');

    $C6: // SOF6: differential progressive DCT
      Result := S.Fail('sof6 marker found, image is coded diff. progressive');

    $C7: // SOF7: differential lossless
      Result := S.Fail('sof7 marker found, image is coded diff. lossless');

    $CB: // SOF11: arithmetic lossless - out of scope, same as SOF3
      Result := S.Fail('sof11 marker found, image is coded arithm. lossless');

    $CC: // DAC segment (arithmetic conditioning tables)
      begin
        P := HPos;
        while P + 2 <= Len do
        begin
          TC := LBits(Segment[P], 4);
          TB := RBits(Segment[P], 4);
          if TB >= 4 then
            Exit(S.FailFmt('invalid arithmetic table id %d in dac segment', [TB]));
          if TC = 0 then
          begin
            // DC table: Cs = (U shl 4) or L
            S.ArithDcL[TB] := RBits(Segment[P + 1], 4);
            S.ArithDcU[TB] := LBits(Segment[P + 1], 4);
          end
          else
            // AC table: Cs = Kx directly
            S.ArithAcK[TB] := Segment[P + 1];
          Inc(P, 2);
        end;
        Result := True;
      end;

    $CD: // SOF13: arithmetic differential sequential DCT
      Result := S.Fail('sof13 marker found, image is coded arithm. diff. sequential');

    $CE: // SOF14: arithmetic differential progressive DCT
      Result := S.Fail('sof14 marker found, image is coded arithm. diff. progressive');

    $CF: // SOF15: arithmetic differential lossless
      Result := S.Fail('sof15 marker found, image is coded arithm. diff. lossless');

    // APP0..APP15 and COM: nothing to do.
    $E0..$EF, $FE:
      Result := True;

    // RST0..RST7 are out of place in the header.
    $D0..$D7:
      Result := S.Fail('rst marker found out of place');

    $D8: // SOI
      Result := S.Fail('soi marker found out of place');

    $D9: // EOI
      Result := S.Fail('eoi marker found out of place');

  else
    // Unknown marker segment: a warning, not an error.
    Result := True;
    S.ErrorMessage := Format('unknown marker found: FF %2X', [AType]);
    S.ErrorLevel := 1;
  end;
end;

{==============================================================================
  RebuildHeader
 ==============================================================================}

function RebuildHeader(S: TPjgState): Boolean;
var
  HdrW: TPjgMemoryWriter;
  AType: Byte;
  Len, HPos: Cardinal;
begin
  HdrW := TPjgMemoryWriter.Create;
  try
    HPos := 0;
    // Header parser loop.
    while Integer(HPos) + 4 <= S.Hdrs do
    begin
      AType := S.HdrData[HPos + 1];
      Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));
      // Discard any unneeded meta info.
      if (AType = $DA) or (AType = $C4) or (AType = $DB) or
         (AType = $C0) or (AType = $C1) or (AType = $C2) or
         (AType = $DD) then
        HdrW.Write(@S.HdrData[HPos], Len);
      Inc(HPos, Len);
    end;

    // Replace the current header with the new one.
    S.HdrData := HdrW.GetData;
    S.Hdrs := HdrW.NumBytesWritten;
  finally
    HdrW.Free;
  end;

  Result := True;
end;

end.
