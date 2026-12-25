{==============================================================================
  PackJPG.JpegIO  -  Delphi port of packjpg.cpp, part 6a of 7

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 3480-3985:

    read_jpeg  -> ReadJpeg   splits a JPEG into header, entropy and garbage
    merge_jpeg -> MergeJpeg  puts those three back together again

  These two are exact inverses; between them sit decode_jpeg and recode_jpeg
  (PackJPG.JpegCodec) which turn the entropy stream into coefficients and back.

  What ReadJpeg produces
    HdrData   every marker segment concatenated, scan payloads removed
    HuffData  the entropy-coded bytes of every scan, with 0xFF00 stuffing
              collapsed back to plain 0xFF and restart markers stripped
    ScnP      byte offset in HuffData where each scan starts (ScnC + 1 entries)
    RstP      byte offsets where restart markers were removed
    RstErr    per scan count of restart markers that were in the wrong place
    GrbgData  anything trailing after EOI

  MergeJpeg reverses all of it: re-stuffs 0xFF, reinserts restart markers at
  the recorded offsets, replays the false ones, and appends the garbage.

  Decompression-bomb guards
    MergeJpeg is the point where a small .pjg turns back into a large .jpg, so
    it carries two limits, checked both up front on an estimate and again on
    the real output size: an absolute cap (TPjgState.MaxOutputSize) and a
    blowup ratio relative to the compressed input. The C++ uses process-wide
    globals for these; here they are fields on the state object, so two
    conversions can run with different limits and no locking.
 ==============================================================================}
unit PackJPG.JpegIO;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.State, PackJPG.JpegLS;

const
  { Tier 2 of the bomb guard: how much larger than its .pjg a reconstructed
    JPEG is allowed to be, plus a floor so that tiny inputs are not judged by
    ratio alone. Straight from the C++. }
  PJG_MAX_BLOWUP_RATIO   = 500;
  PJG_BLOWUP_FLOOR_BYTES = 1048576;

function ReadJpeg(S: TPjgState): Boolean;
function MergeJpeg(S: TPjgState): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.JpegHeader;

{==============================================================================
  ReadJpeg
 ==============================================================================}

function ReadJpeg(S: TPjgState): Boolean;
var
  Segment: TBytes;
  SSize: Integer;
  AType: Byte;
  Len, Crst, CPos: Cardinal;
  Tmp: Byte;
  HuffW, HdrW, GrbgW: TPjgMemoryWriter;
  Ok: Boolean;
  JlsData: TBytes;
begin
  { The JPEG-LS branch of the original lives here. This build has the same
    stubs the C++ uses on Windows, so JpegLSDetect always says no and the
    normal path runs - see PackJPG.JpegLS for the full explanation. }
  if JpegLSSupported then
  begin
    JlsData := S.StrIn.GetData;
    if (Length(JlsData) > 0) and JpegLSDetect(@JlsData[0], Length(JlsData)) then
      Exit(S.Fail(JPEGLS_UNSUPPORTED_MSG));
  end;

  AType := $00;
  Len := 0;
  Crst := 0;
  CPos := 0;
  S.ScnC := 0;   // preset the count of scans

  SSize := 1024;
  SetLength(Segment, SSize);

  HdrW := TPjgMemoryWriter.Create;
  S.Hdrs := 0;
  // Pre-reserve roughly the input size: the entropy data is usually the bulk.
  HuffW := TPjgMemoryWriter.Create(S.StrIn.Size);
  S.Hufs := 0;

  Ok := True;
  try
    // JPEG reader loop.
    while True do
    begin
      if (AType = $DA) and S.JpgArithCoded then
      begin
        { Arithmetic scan: captured verbatim. The QM coder destuffs itself, so
          0xFF00 pairs and restart markers stay exactly where they are. }
        if Length(S.ScnP) < S.ScnC + 2 then
          SetLength(S.ScnP, S.ScnC + 2);
        S.ScnP[S.ScnC] := HuffW.NumBytesWritten;

        while True do
        begin
          if not S.StrIn.TryReadByte(Tmp) then
            Break;
          if Tmp <> $FF then
          begin
            HuffW.WriteByte(Tmp);
            Continue;
          end;
          { Tmp = 0xFF: peek the next byte BEFORE writing anything. If this
            turns out to be a real terminating marker, neither byte belongs to
            the scan payload. Writing the leading 0xFF unconditionally used to
            leak one byte into the scan per marker hit, corrupting every scan
            after the first with an accumulating +1 offset. }
          if not S.StrIn.TryReadByte(Tmp) then
          begin
            HuffW.WriteByte($FF);
            Break;
          end;
          if Tmp = $00 then
          begin
            // Stuffing: keep both bytes verbatim.
            HuffW.WriteByte($FF);
            HuffW.WriteByte($00);
          end
          else if (Tmp >= $D0) and (Tmp <= $D7) then
          begin
            // Restart marker: keep verbatim and record its exact offset.
            HuffW.WriteByte($FF);
            HuffW.WriteByte(Tmp);
            if Length(S.RstP) < S.RstC + 1 then
              SetLength(S.RstP, S.RstC + 16);
            S.RstP[S.RstC] := HuffW.NumBytesWritten;
            Inc(S.RstC);
          end
          else
          begin
            // Real marker: these two bytes belong to the next header segment.
            Inc(S.ScnC);
            Segment[0] := $FF;
            Segment[1] := Tmp;
            Break;
          end;
        end;
      end
      else if AType = $DA then
      begin
        // The last marker was SOS: switch to Huffman data reading mode.
        CPos := 0;
        Crst := 0;
        while True do
        begin
          if not S.StrIn.TryReadByte(Tmp) then
            Break;

          // non-0xFF loop
          if Tmp <> $FF then
          begin
            Crst := 0;
            while Tmp <> $FF do
            begin
              HuffW.WriteByte(Tmp);
              if not S.StrIn.TryReadByte(Tmp) then
                Break;
            end;
          end;

          // treatment of 0xFF
          if Tmp = $FF then
          begin
            if not S.StrIn.TryReadByte(Tmp) then
              Break;
            if Tmp = $00 then
            begin
              Crst := 0;
              // The stuffed zero is not needed; write only the 0xFF.
              HuffW.WriteByte($FF);
            end
            else if Tmp = Byte($D0 + (CPos mod 8)) then
            begin
              // Restart marker: increment the counters, drop the marker.
              Inc(CPos);
              Inc(Crst);
            end
            else
            begin
              // Anything else is left to the header parser.
              if (Crst > 0) and (S.RstErr = nil) then
                SetLength(S.RstErr, S.ScnC + 1);
              if S.RstErr <> nil then
              begin
                if Length(S.RstErr) < S.ScnC + 1 then
                  SetLength(S.RstErr, S.ScnC + 1);
                if Crst > 255 then
                begin
                  S.ErrorMessage := Format('Severe false use of RST markers (%d)', [Crst]);
                  S.ErrorLevel := 1;
                  Crst := 255;
                end;
                S.RstErr[S.ScnC] := Byte(Crst);
              end;
              // End of the current scan.
              Inc(S.ScnC);
              Segment[0] := $FF;
              Segment[1] := Tmp;
              Break;
            end;
          end
          else
            // End of file.
            Break;
        end;
      end
      else
      begin
        // Read in the next marker.
        if S.StrIn.Read(@Segment[0], 2) <> 2 then
          Break;
        if Segment[0] <> $FF then
        begin
          // Ugly fix for incorrect marker segment sizes.
          S.ErrorMessage := Format('size mismatch in marker segment FF %2X', [AType]);
          S.ErrorLevel := 2;
          if AType = $FE then
          begin
            // If the last marker was COM, try again.
            if S.StrIn.Read(@Segment[0], 2) <> 2 then
              Break;
            if Segment[0] = $FF then
              S.ErrorLevel := 1;
          end;
          if S.ErrorLevel = 2 then
          begin
            Ok := False;
            Break;
          end;
        end;
      end;

      // Read the segment type.
      AType := Segment[1];

      { SOF always precedes the first SOS, so this flag is set before the
        scan-reading branch above ever needs it. }
      if (AType = $C9) or (AType = $CA) or (AType = $CB) then
        S.JpgArithCoded := True;

      // A quick exit on EOI.
      if AType = $D9 then
      begin
        S.HdrData := HdrW.GetData;
        S.Hdrs := HdrW.NumBytesWritten;
        S.HuffData := HuffW.GetData;
        S.Hufs := HuffW.NumBytesWritten;
        // Final bound for the arithmetic scan positions.
        if S.JpgArithCoded and (S.ScnP <> nil) then
          S.ScnP[S.ScnC] := S.Hufs;
        Break;
      end;

      // Read the next segment's length and check it.
      if S.StrIn.Read(@Segment[2], 2) <> 2 then
        Break;
      Len := 2 + Cardinal(B_SHORT(Segment[2], Segment[3]));
      if Len < 4 then
        Break;

      // Grow the segment buffer if needed.
      if Cardinal(SSize) < Len then
      begin
        SetLength(Segment, Len);
        SSize := Len;
      end;

      // Read the rest of the segment and store it in the header writer.
      if S.StrIn.Read(@Segment[4], Len - 4) <> Integer(Len - 4) then
        Break;
      HdrW.Write(@Segment[0], Len);
    end;
    // JPEG reader loop end.
  finally
    HdrW.Free;
    HuffW.Free;
  end;

  if not Ok then
    Exit(False);

  // Check that everything went OK.
  if (S.Hdrs = 0) or (S.Hufs = 0) then
    Exit(S.Fail('unexpected end of data encountered'));

  // Store any garbage after EOI.
  if S.StrIn.TryReadByte(Tmp) then
  begin
    GrbgW := TPjgMemoryWriter.Create;
    try
      GrbgW.WriteByte(Tmp);
      while True do
      begin
        Len := S.StrIn.Read(@Segment[0], SSize);
        if Len = 0 then
          Break;
        GrbgW.Write(@Segment[0], Len);
      end;
      S.GrbgData := GrbgW.GetData;
      S.Grbs := GrbgW.NumBytesWritten;
    finally
      GrbgW.Free;
    end;
  end
  else
    S.Grbs := 0;

  // Get the file size.
  S.JpgFileSize := S.StrIn.Size;

  // Parse the header for image info.
  Result := SetupImgInfo(S);
end;

{==============================================================================
  MergeJpeg
 ==============================================================================}

function MergeJpeg(S: TPjgState): Boolean;
const
  SOI: array[0..1] of Byte = ($FF, $D8);
  EOI: array[0..1] of Byte = ($FF, $D9);
  MRK = $FF;   // marker start
  STV = $00;   // 0xFF stuff value
var
  Rst: Byte;
  AType: Byte;
  Len, HPos, IPos, RPos, CPos, Scan, Tmp: Cardinal;
  Est, RatioLimit: Int64;

  function ComputeRatioLimit: Int64;
  begin
    if S.PjgFileSize > (High(Int64) div PJG_MAX_BLOWUP_RATIO) then
      Result := High(Int64)
    else
      Result := (S.PjgFileSize * PJG_MAX_BLOWUP_RATIO) + PJG_BLOWUP_FLOOR_BYTES;
  end;

begin
  { The JPEG-LS reconstruction path of the original goes here; the stubs in
    this build make it unreachable. }
  if S.JpgJpegLS then
    Exit(S.Fail('JPEG-LS reconstruct: ' + JPEGLS_UNSUPPORTED_MSG));

  AType := $00;
  Len := 0;
  HPos := 0;
  RPos := 0;
  CPos := 0;
  Scan := 1;

  { Decompression-bomb guard, before decoding. Two tiers: an absolute cap and
    a blowup ratio. The estimate is a lower bound - 0xFF stuffing and restart
    markers only add to it. }
  Est := Int64(4) + S.Hdrs + S.Hufs + S.Grbs;
  if (S.MaxOutputSize > 0) and (Est > Int64(S.MaxOutputSize)) then
    Exit(S.FailFmt('output size limit exceeded: reconstructed JPEG would be at ' +
      'least %d bytes (limit %u)', [Est, S.MaxOutputSize]));
  RatioLimit := ComputeRatioLimit;
  if Est > RatioLimit then
    Exit(S.FailFmt('blowup ratio exceeded: est %d B from %d B input (limit %d)',
      [Est, S.PjgFileSize, RatioLimit]));

  // Write SOI.
  S.StrOut.Write(@SOI[0], 2);

  // JPEG writing loop.
  while True do
  begin
    // Store the current header position.
    Tmp := HPos;

    // Seek till start-of-scan.
    AType := $00;
    while AType <> $DA do
    begin
      if Integer(HPos) + 4 > S.Hdrs then
        Break;
      AType := S.HdrData[HPos + 1];
      Len := 2 + Cardinal(B_SHORT(S.HdrData[HPos + 2], S.HdrData[HPos + 3]));
      Inc(HPos, Len);
    end;

    // Write the header data.
    if HPos > Tmp then
      S.StrOut.Write(@S.HdrData[Tmp], HPos - Tmp);

    // Get out if the last marker segment was not SOS.
    if AType <> $DA then
      Break;

    if S.JpgArithCoded then
    begin
      { Arithmetic scans already carry real FF-Dn restart markers and FF00
        stuffing verbatim, so there is no re-stuffing and no reinsertion. }
      S.StrOut.Write(@S.HuffData[S.ScnP[Scan - 1]],
        S.ScnP[Scan] - S.ScnP[Scan - 1]);
    end
    else
    begin
      // (Re)set the corrected restart position.
      CPos := 0;

      // Write and expand the huffman coded image data.
      IPos := S.ScnP[Scan - 1];
      while IPos < S.ScnP[Scan] do
      begin
        // Write the current byte.
        S.StrOut.WriteByte(S.HuffData[IPos]);
        // Stuff if needed.
        if S.HuffData[IPos] = $FF then
          S.StrOut.WriteByte(STV);
        // Insert restart markers if needed.
        if S.RstP <> nil then
          if IPos = S.RstP[RPos] then
          begin
            Rst := Byte($D0 + (CPos mod 8));
            S.StrOut.WriteByte(MRK);
            S.StrOut.WriteByte(Rst);
            Inc(RPos);
            Inc(CPos);
          end;
        Inc(IPos);
      end;

      // Insert false restart markers at the end if needed.
      if S.RstErr <> nil then
        while S.RstErr[Scan - 1] > 0 do
        begin
          Rst := Byte($D0 + (CPos mod 8));
          S.StrOut.WriteByte(MRK);
          S.StrOut.WriteByte(Rst);
          Inc(CPos);
          Dec(S.RstErr[Scan - 1]);
        end;
    end;

    // Proceed with the next scan.
    Inc(Scan);
  end;

  // Write EOI.
  S.StrOut.Write(@EOI[0], 2);

  // Write the garbage if needed.
  if S.Grbs > 0 then
    S.StrOut.Write(@S.GrbgData[0], S.Grbs);

  if S.StrOut.HasError then
    Exit(S.Fail('write error, possibly drive is full'));

  { MergeJpeg writes the reconstructed JPG, so this sets JpgFileSize.
    PjgFileSize was set when the .pjg was read and must not be overwritten. }
  S.JpgFileSize := S.StrOut.NumBytesWritten;

  // Decompression-bomb guard, exact. The entry estimate is a lower bound;
  // this catches outputs that slipped past it.
  if (S.MaxOutputSize > 0) and (S.JpgFileSize > Int64(S.MaxOutputSize)) then
    Exit(S.FailFmt('output size limit exceeded: reconstructed JPEG is %d ' +
      'bytes (limit %u)', [S.JpgFileSize, S.MaxOutputSize]));
  RatioLimit := ComputeRatioLimit;
  if S.JpgFileSize > RatioLimit then
    Exit(S.FailFmt('blowup ratio exceeded: %d B from %d B input (limit %d)',
      [S.JpgFileSize, S.PjgFileSize, RatioLimit]));

  Result := True;
end;

end.
