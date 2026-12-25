{==============================================================================
  PackJPG  -  Delphi port of packjpg.cpp, part 7 of 7: container and public API

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  Covers packjpg.cpp lines 5498-6120 plus the library entry points:

    pack_pjg              -> PackPjg     coefficients -> .pjg container
    unpack_pjg            -> UnpackPjg   .pjg container -> coefficients
    pjg_read_header_codes -> ReadHeaderCodes
    check_file            -> DetectFileType

  THIS UNIT REPLACES PackJPGDLL.pas. Two families of entry points:

  1. TBytes, for ordinary Delphi code:

    function CompressWithPackJPG  (const Input: TBytes; out Output: TBytes;
                                   out ErrMsg: string): Boolean;
    function DecompressWithPackJPG(const Input: TBytes; out Output: TBytes;
                                   out ErrMsg: string): Boolean;

  2. Raw pointers, for buffer-oriented callers such as PrecompMedia, which
     already has a source block and a destination block and does not want a
     TBytes round trip in between. These replace pjglib_init_streams +
     pjglib_convert_stream2mem:

    function CompressJPG  (Input: PByte; InSize: NativeInt;
                           Output: PByte; var OutSize: NativeInt): Boolean;
    function DecompressJPG(Input: PByte; InSize: NativeInt;
                           Output: PByte; var OutSize: NativeInt): Boolean;

     OutSize is in/out: capacity on the way in, bytes produced on the way out.
     Nothing is ever written past the capacity - the call fails instead. For
     the case where the size is not known in advance there are ...Alloc
     variants that hand back a GetMem block you release with
     FreePackJPGBuffer. Errors land in PackJPGLastError (a threadvar) or in
     the ErrMsg overloads.

  What went away with the DLL
    * No packJPG.dll to ship, load, or version-match.
    * No thread affinity rule. The C++ keeps its state in THREAD_LOCAL globals,
      so init_streams and the matching convert had to run on the same thread.
      All of that state is a TPjgState object here, so the only rule left is
      the ordinary one: do not share an object between threads. Call the
      functions below from any thread, or from several at once.
    * No global settings that need a lock around set-then-convert. Limits and
      options are per call.

  PJG container layout (sequential path, format version 40 / 0x28)
    "JS"                       magic
    [0x00 nois_trs[4] segm_cnt[4]]   only when settings are not automatic
    0x02                       sub-marker: v4.0b features (diagonal DC ctx)
    0x28                       version byte, ends the sub-marker run
    <arithmetic coded stream>  header, padbit, rst_err, then per component:
                               zstscan, zdst_high, ac_high, zdst_low, ac_low,
                               dc; finally a garbage flag and garbage data.

  Not supported by this build, and refused with a clear message rather than
  mis-decoded: the 0x01 (-sfth parallel component streams) and 0x03 (JPEG-LS)
  sub-markers. Neither is produced by a standard Windows packJPG build. See
  PackJPG.JpegLS and the notes in PackJPG.JpegCodec for the reasoning.
 ==============================================================================}
unit PackJPG;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.AriCoder, PackJPG.State, PackJPG.JpegLS;

const
  PJG_MAGIC_0 = Ord('J');
  PJG_MAGIC_1 = Ord('S');
  FORMAT_VERSION_CURRENT = 40;   // 0x28

type
  { Options for a single conversion. Defaults match the C++ defaults. }
  TPackJPGOptions = record
    DiscardMeta: Boolean;   // -d: drop APPn/COM segments (LOSSY, off by default)
    MaxOutputSize: Cardinal;// decompression-bomb cap, 0 = unlimited
    class function Default: TPackJPGOptions; static;
  end;

{ ---------------------------------------------------------------------------
  Public API - the replacement for PackJPGDLL.pas
  --------------------------------------------------------------------------- }

// JPEG -> PJG. Returns False and fills ErrMsg on failure.
function CompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean; overload;
function CompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string; const Options: TPackJPGOptions): Boolean; overload;

// PJG -> JPEG. Returns False and fills ErrMsg on failure.
function DecompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean; overload;
function DecompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string; const Options: TPackJPGOptions): Boolean; overload;

{ Converts in whichever direction the input calls for: a JPEG is compressed,
  a PJG is decompressed. Mirrors what the CLI does. }
function ConvertWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean;

{ ---------------------------------------------------------------------------
  Pointer API - caller supplies both buffers

  JPEG -> PJG (CompressJPG) and PJG -> JPEG (DecompressJPG).

    Input  / InSize   the source block. Not modified, not kept.
    Output / OutSize  the destination block. On entry OutSize is how many
                      bytes Output can hold; on success it is set to how many
                      were actually produced.

  The writer stops at the capacity and reports failure, so a too-small Output
  gives False rather than a buffer overrun. Output may be nil only when
  OutSize is 0, which turns the call into a "would this work" probe - it still
  does the full conversion, so it is not a cheap way to measure the size; use
  the ...Alloc form instead if you need the result anyway.
  --------------------------------------------------------------------------- }
function CompressJPGEx(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;
function CompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean; overload;
function CompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean; overload;

  function DecompressJPGEx(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;

function DecompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean; overload;
function DecompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean; overload;

{ ---------------------------------------------------------------------------
  Pointer API - the codec allocates the output

  For when the output size is not known ahead of time. Output comes back as a
  GetMem block that belongs to the CALLER: release it with FreePackJPGBuffer
  (same contract as PackMp3Buf's CompressWithPackmp3 / FreePackmp3Buffer).
  On failure Output is nil and there is nothing to free.
  --------------------------------------------------------------------------- }
  function CompressJPGMalloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
function CompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean; overload;
function CompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean; overload;

  function DecompressJPGMalloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
function DecompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean; overload;
function DecompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean; overload;

procedure FreePackJPGBuffer(var Buf: PByte);

{ Message from the most recent failed pointer-API call on THIS thread.
  Empty after a successful call. }
function PackJPGLastError: string;

{ Looks at the first two bytes: returns F_JPG, F_PJG or F_UNK (PackJPG.Tables). }
function DetectFileType(const Input: TBytes): Integer; overload;
function DetectFileType(Input: PByte; InSize: NativeInt): Integer; overload;

function PackJPGVersionInfo: string;

{ ---------------------------------------------------------------------------
  Lower level, for callers that want to drive the pipeline themselves
  --------------------------------------------------------------------------- }
function PackPjg(S: TPjgState; DiscardMeta: Boolean): Boolean;
function UnpackPjg(S: TPjgState; DiscardMeta: Boolean): Boolean;
function ReadHeaderCodes(S: TPjgState; out Info: TPjgHeaderInfo): Boolean;

implementation

uses
  PackJPG.Tables, PackJPG.Predict, PackJPG.PjgEncode, PackJPG.PjgDecode,
  PackJPG.JpegHeader, PackJPG.JpegIO, PackJPG.JpegCodec;

class function TPackJPGOptions.Default: TPackJPGOptions;
begin
  Result.DiscardMeta := False;
  Result.MaxOutputSize := 256 * 1024 * 1024;
end;

function PackJPGVersionInfo: string;
begin
  Result := Format('packJPG native Delphi port, PJG format version %d (0x%.2x)',
    [FORMAT_VERSION_CURRENT, FORMAT_VERSION_CURRENT]);
end;

function DetectFileType(Input: PByte; InSize: NativeInt): Integer;
begin
  if (Input = nil) or (InSize < 2) then
    Exit(F_UNK);
  if (Input[0] = $FF) and (Input[1] = $D8) then
    Result := F_JPG
  else if (Input[0] = PJG_MAGIC_0) and (Input[1] = PJG_MAGIC_1) then
    Result := F_PJG
  else
    Result := F_UNK;
end;

function DetectFileType(const Input: TBytes): Integer;
begin
  if Length(Input) < 2 then
    Result := F_UNK
  else
    Result := DetectFileType(@Input[0], Length(Input));
end;

{ Per-thread error slot for the short pointer-API overloads. A threadvar and
  not a plain global, so two threads converting at once cannot overwrite each
  other's message. }
threadvar
  GLastError: string;

function PackJPGLastError: string;
begin
  Result := GLastError;
end;

{==============================================================================
  PackPjg
 ==============================================================================}

function PackPjg(S: TPjgState; DiscardMeta: Boolean): Boolean;
var
  Enc: TPjgAriEncoder;
  Cmp: Integer;
  HCode: Byte;
begin
  if S.JpgJpegLS then
    Exit(S.Fail('JPEG-LS JXL encode: ' + JPEGLS_UNSUPPORTED_MSG));

  // Reset the feature flags; the sequential path re-enables them below.
  S.PjgUseCrossCompNow := False;
  S.PjgUseDiagDcNow := False;

  // PJG header: magic.
  S.StrOut.WriteByte(PJG_MAGIC_0);
  S.StrOut.WriteByte(PJG_MAGIC_1);

  // Store the settings if they are not automatic.
  if not S.AutoSet then
  begin
    S.StrOut.WriteByte($00);
    S.StrOut.Write(@S.NoisTrs[0], 4);
    S.StrOut.Write(@S.SegmCnt[0], 4);
  end;

  { The 0x02 sub-marker goes BEFORE the version byte to signal v4.0b features
    (diagonal DC context). A v4.0/v4.0a binary reading this stops with
    "unknown header code" rather than misdecoding; a v4.0b binary reading a
    v4.0a file simply never sets the flag. }
  S.StrOut.WriteByte($02);

  // Store the version number.
  HCode := FORMAT_VERSION_CURRENT;
  S.StrOut.WriteByte(HCode);

  // v4.0b sequential: cross-component DC and diagonal DC context are both on.
  S.PjgUseCrossCompNow := True;
  S.PjgUseDiagDcNow := True;

  Enc := TPjgAriEncoder.Create(S.StrOut);
  try
    // Discard meta information from the header if the option is set.
    if DiscardMeta then
      if not RebuildHeader(S) then
        Exit(False);

    // Optimize the header for compression.
    if not OptimizeHeader(S) then
      Exit(False);

    // Set the pad bit to 1 if it was never set (an image with no scans).
    if S.PadBit = -1 then
      S.PadBit := 1;

    // Encode the JPEG header.
    if not PjgEncodeGeneric(S, Enc, @S.HdrData[0], S.Hdrs) then
      Exit(False);

    if not PjgEncodeBit(S, Enc, Byte(S.PadBit)) then
      Exit(False);

    if S.RstErr = nil then
    begin
      if not PjgEncodeBit(S, Enc, 0) then
        Exit(False);
    end
    else
    begin
      if not PjgEncodeBit(S, Enc, 1) then
        Exit(False);
      if not PjgEncodeGeneric(S, Enc, @S.RstErr[0], S.ScnC) then
        Exit(False);
    end;

    // Per component, in the order the decoder expects.
    for Cmp := 0 to S.CmpC - 1 do
    begin
      if not PjgEncodeZstScan(S, Enc, Cmp) then Exit(False);
      if not PjgEncodeZdstHigh(S, Enc, Cmp) then Exit(False);
      if not PjgEncodeAcHigh(S, Enc, Cmp) then Exit(False);
      if not PjgEncodeZdstLow(S, Enc, Cmp) then Exit(False);
      if not PjgEncodeAcLow(S, Enc, Cmp) then Exit(False);
      if not PjgEncodeDc(S, Enc, Cmp) then Exit(False);
    end;

    // Trailing garbage.
    if S.Grbs > 0 then
    begin
      if not PjgEncodeBit(S, Enc, 1) then
        Exit(False);
      if not PjgEncodeGeneric(S, Enc, @S.GrbgData[0], S.Grbs) then
        Exit(False);
    end
    else
      if not PjgEncodeBit(S, Enc, 0) then
        Exit(False);
  finally
    // Destroying the encoder finalizes it, flushing the last bits.
    Enc.Free;
  end;

  if S.StrOut.HasError then
    Exit(S.Fail('write error, possibly drive is full'));

  S.PjgFileSize := S.StrOut.NumBytesWritten;
  Result := True;
end;

{==============================================================================
  ReadHeaderCodes
 ==============================================================================}

function ReadHeaderCodes(S: TPjgState; out Info: TPjgHeaderInfo): Boolean;
var
  HCode: Byte;
begin
  FillChar(Info, SizeOf(Info), 0);

  while True do
  begin
    if not S.StrIn.TryReadByte(HCode) then
      Exit(S.Fail('unexpected end of file in PJG header'));

    if HCode = $00 then
    begin
      // Compression settings stored in the file.
      if (S.StrIn.Read(@Info.NoisTrs[0], 4) <> 4) or
         (S.StrIn.Read(@Info.SegmCnt[0], 4) <> 4) then
        Exit(S.Fail('unexpected end of file in PJG settings block'));
      Info.HasSettings := True;
    end
    else if HCode = $01 then
      // -sfth parallel format: component streams stored independently.
      Info.ParallelFmt := True
    else if HCode = $03 then
      // JPEG-LS sub-marker: pixels stored as JXL plus a container template.
      Info.JpegLS := True
    else if HCode = $02 then
      // v4.0b sub-marker: diagonal DC context and later features.
      Info.V40bFeatures := True
    else if HCode >= $14 then
    begin
      if HCode <> FORMAT_VERSION_CURRENT then
        Exit(S.FailFmt('incompatible file (version byte 0x%.2x); this build ' +
          'accepts 0x%.2x.', [HCode, FORMAT_VERSION_CURRENT]));
      Info.Version := HCode;
      Exit(True);
    end
    else
      Exit(S.Fail('unknown header code, use newer version of packJPG'));
  end;
end;

{==============================================================================
  UnpackPjg
 ==============================================================================}

function UnpackPjg(S: TPjgState; DiscardMeta: Boolean): Boolean;
var
  Dec_: TPjgAriDecoder;
  Hdr: TPjgHeaderInfo;
  Cb: Byte;
  Cmp, Dummy: Integer;
  V40bFeatures: Boolean;
begin
  S.DecodedFromSfth := False;
  S.FormatVersionRead := 0;
  S.PjgUseCrossCompNow := False;
  S.PjgUseDiagDcNow := False;

  if not ReadHeaderCodes(S, Hdr) then
    Exit(False);

  S.FormatVersionRead := Hdr.Version;
  S.DecodedFromSfth := Hdr.ParallelFmt;
  S.JpgJpegLS := Hdr.JpegLS;
  if Hdr.JpegLS then
    S.JpgWasJpegLSOut := True;
  V40bFeatures := Hdr.V40bFeatures;

  if Hdr.HasSettings then
  begin
    Move(Hdr.NoisTrs[0], S.NoisTrs[0], MAX_CMP);
    Move(Hdr.SegmCnt[0], S.SegmCnt[0], MAX_CMP);
    S.AutoSet := False;
  end;

  { Two container variants this build cannot handle. Both are refused with a
    clear message rather than misdecoded - see the unit header. }
  if Hdr.JpegLS then
    Exit(S.Fail('this .pjg holds a JPEG-LS image (0x03 sub-marker); ' +
      JPEGLS_UNSUPPORTED_MSG));
  if Hdr.ParallelFmt then
    Exit(S.Fail('this .pjg uses the parallel -sfth component format ' +
      '(0x01 sub-marker), which this build does not support'));

  // Sequential path.
  S.PjgUseCrossCompNow := True;
  S.PjgUseDiagDcNow := V40bFeatures;

  Dec_ := TPjgAriDecoder.Create(S.StrIn);
  try
    // JPEG header.
    if not PjgDecodeGeneric(S, Dec_, S.HdrData, S.Hdrs) then
      Exit(False);

    if not PjgDecodeBit(S, Dec_, Cb) then
      Exit(False);
    S.PadBit := ShortInt(Cb);

    if not PjgDecodeBit(S, Dec_, Cb) then
      Exit(False);
    if Cb = 1 then
      // The C++ passes NULL for the length here and relies on the end symbol.
      if not PjgDecodeGeneric(S, Dec_, S.RstErr, Dummy) then
        Exit(False);

    if not UnoptimizeHeader(S) then
      Exit(False);
    if DiscardMeta then
      if not RebuildHeader(S) then
        Exit(False);
    if not SetupImgInfo(S) then
      Exit(False);

    for Cmp := 0 to S.CmpC - 1 do
    begin
      if not PjgDecodeZstScan(S, Dec_, Cmp) then Exit(False);
      if not PjgDecodeZdstHigh(S, Dec_, Cmp) then Exit(False);
      if not PjgDecodeAcHigh(S, Dec_, Cmp) then Exit(False);
      if not PjgDecodeZdstLow(S, Dec_, Cmp) then Exit(False);
      if not PjgDecodeAcLow(S, Dec_, Cmp) then Exit(False);
      if not PjgDecodeDc(S, Dec_, Cmp) then Exit(False);
      if Dec_.IsCorrupt then
        Exit(S.Fail('corrupt stream: decoder could not make progress'));
    end;

    if not PjgDecodeBit(S, Dec_, Cb) then
      Exit(False);
    if Cb = 0 then
      S.Grbs := 0
    else
      if not PjgDecodeGeneric(S, Dec_, S.GrbgData, S.Grbs) then
        Exit(False);
  finally
    Dec_.Free;
  end;

  S.PjgFileSize := S.StrIn.Size;
  Result := True;
end;

{==============================================================================
  Public API
 ==============================================================================}

{ ---------------------------------------------------------------------------
  TPjgFixedWriter - a TPjgWriter over a caller-owned block of memory.

  TPjgMemoryWriter grows a TBytes; this one cannot grow. Once the capacity is
  reached it copies nothing more and latches HasError, which is what turns a
  too-small destination buffer into a clean False instead of a heap smash.
  --------------------------------------------------------------------------- }
type
  TPjgFixedWriter = class(TPjgWriter)
  private
    FData: PByte;
    FCapacity: NativeInt;
    FCount: NativeInt;
    FError: Boolean;
  public
    constructor Create(ADest: PByte; ACapacity: NativeInt);

    function Write(Src: PByte; Count: Integer): Integer; overload; override;
    function Write(const Bytes: TBytes): Integer; overload; override;
    function WriteByte(B: Byte): Boolean; override;

    function GetData: TBytes; override;
    procedure Reset; override;
    function NumBytesWritten: Integer; override;
    function HasError: Boolean; override;
  end;

constructor TPjgFixedWriter.Create(ADest: PByte; ACapacity: NativeInt);
begin
  inherited Create;
  FData := ADest;
  if ACapacity < 0 then
    ACapacity := 0;
  FCapacity := ACapacity;
  FCount := 0;
  FError := (ADest = nil) and (ACapacity > 0);
end;

function TPjgFixedWriter.Write(Src: PByte; Count: Integer): Integer;
var
  Room: NativeInt;
begin
  if (Count <= 0) or (Src = nil) then
    Exit(0);
  Room := FCapacity - FCount;
  if Count > Room then
  begin
    // Out of room: refuse the write outright rather than truncating, so the
    // buffer never holds a half written marker or segment.
    FError := True;
    Exit(0);
  end;
  Move(Src^, (FData + FCount)^, Count);
  Inc(FCount, Count);
  Result := Count;
end;

function TPjgFixedWriter.Write(const Bytes: TBytes): Integer;
begin
  if Length(Bytes) = 0 then
    Result := 0
  else
    Result := Write(@Bytes[0], Length(Bytes));
end;

function TPjgFixedWriter.WriteByte(B: Byte): Boolean;
begin
  if FCount >= FCapacity then
  begin
    FError := True;
    Exit(False);
  end;
  (FData + FCount)^ := B;
  Inc(FCount);
  Result := True;
end;

function TPjgFixedWriter.GetData: TBytes;
begin
  SetLength(Result, FCount);
  if FCount > 0 then
    Move(FData^, Result[0], FCount);
end;

procedure TPjgFixedWriter.Reset;
begin
  FCount := 0;
  FError := False;
end;

function TPjgFixedWriter.NumBytesWritten: Integer;
begin
  Result := Integer(FCount);
end;

function TPjgFixedWriter.HasError: Boolean;
begin
  Result := FError;
end;

{ ---------------------------------------------------------------------------
  RunPipeline - the one place the conversion chain lives.

  Every public entry point below builds a reader and a writer, hands them to
  this, and then decides what to do with the bytes. Rd and Wr stay owned by
  the caller.
  --------------------------------------------------------------------------- }
function RunPipeline(FileType: Integer; Rd: TPjgReader; Wr: TPjgWriter;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean;
var
  S: TPjgState;
begin
  ErrMsg := '';
  S := TPjgState.Create;
  try
    try
      S.MaxOutputSize := Options.MaxOutputSize;
      S.FileType := FileType;
      S.StrIn := Rd;
      S.StrOut := Wr;

      // check_file() consumes the two magic bytes before the codec runs.
      Rd.Skip(2);

      if FileType = F_JPG then
        Result := ReadJpeg(S)
              and DecodeJpeg(S)
              and CheckValueRange(S)
              and AdaptIcos(S)
              and PredictDc(S)
              and CalcZdstLists(S)
              and PackPjg(S, Options.DiscardMeta)
      else
        Result := UnpackPjg(S, Options.DiscardMeta)
              and AdaptIcos(S)
              and UnpredictDc(S)
              and CheckValueRange(S)
              and RecodeJpeg(S)
              and MergeJpeg(S);

      { PackPjg checks this itself, the recode path does not, and a fixed
        writer that ran out of room reports it here. }
      if Result and Wr.HasError then
      begin
        Result := False;
        ErrMsg := 'output buffer too small, or write error';
      end;

      if not Result and (ErrMsg = '') then
        if S.ErrorMessage <> '' then
          ErrMsg := S.ErrorMessage
        else if FileType = F_JPG then
          ErrMsg := 'unknown error during compression'
        else
          ErrMsg := 'unknown error during decompression';
    except
      on E: Exception do
      begin
        ErrMsg := E.ClassName + ': ' + E.Message;
        Result := False;
      end;
    end;
  finally
    S.Free;
  end;
end;

function CompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string; const Options: TPackJPGOptions): Boolean;
var
  Rd: TPjgMemoryReader;
  Wr: TPjgMemoryWriter;
begin
  Output := nil;

  if DetectFileType(Input) <> F_JPG then
  begin
    ErrMsg := 'input is not a JPEG file';
    Exit(False);
  end;

  Rd := TPjgMemoryReader.Create(Input);
  Wr := TPjgMemoryWriter.Create(Length(Input) div 2);
  try
    Result := RunPipeline(F_JPG, Rd, Wr, Options, ErrMsg);
    if Result then
      Output := Wr.GetData;
  finally
    Wr.Free;
    Rd.Free;
  end;
end;

function CompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean;
begin
  Result := CompressWithPackJPG(Input, Output, ErrMsg, TPackJPGOptions.Default);
end;

function DecompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string; const Options: TPackJPGOptions): Boolean;
var
  Rd: TPjgMemoryReader;
  Wr: TPjgMemoryWriter;
begin
  Output := nil;

  if DetectFileType(Input) <> F_PJG then
  begin
    ErrMsg := 'input is not a PJG file';
    Exit(False);
  end;

  Rd := TPjgMemoryReader.Create(Input);
  Wr := TPjgMemoryWriter.Create(Length(Input) * 4);
  try
    Result := RunPipeline(F_PJG, Rd, Wr, Options, ErrMsg);
    if Result then
      Output := Wr.GetData;
  finally
    Wr.Free;
    Rd.Free;
  end;
end;

function DecompressWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean;
begin
  Result := DecompressWithPackJPG(Input, Output, ErrMsg, TPackJPGOptions.Default);
end;

{==============================================================================
  Pointer API
 ==============================================================================}

{ Shared body for CompressJPG / DecompressJPG. }
function ConvertFixed(Want: Integer; Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt; const Options: TPackJPGOptions;
  out ErrMsg: string): Boolean;
var
  Rd: TPjgMemoryReader;
  Wr: TPjgFixedWriter;
  Cap: NativeInt;
begin
  Cap := OutSize;
  OutSize := 0;
  ErrMsg := '';

  if (Input = nil) or (InSize < 2) then
  begin
    ErrMsg := 'no input data';
    Exit(False);
  end;
  if InSize > MaxInt then
  begin
    ErrMsg := 'input larger than 2 GB is not supported';
    Exit(False);
  end;
  if Cap < 0 then
  begin
    ErrMsg := 'negative output capacity';
    Exit(False);
  end;
  if DetectFileType(Input, InSize) <> Want then
  begin
    if Want = F_JPG then
      ErrMsg := 'input is not a JPEG file'
    else
      ErrMsg := 'input is not a PJG file';
    Exit(False);
  end;

  Rd := TPjgMemoryReader.Create(Input, Integer(InSize));
  Wr := TPjgFixedWriter.Create(Output, Cap);
  try
    Result := RunPipeline(Want, Rd, Wr, Options, ErrMsg);
    if Result then
      OutSize := Wr.NumBytesWritten;
  finally
    Wr.Free;
    Rd.Free;
  end;
end;

{ Shared body for CompressJPGAlloc / DecompressJPGAlloc. }
function ConvertAlloc(Want: Integer; Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt; const Options: TPackJPGOptions;
  out ErrMsg: string): Boolean;
var
  Rd: TPjgMemoryReader;
  Wr: TPjgMemoryWriter;
  N: Integer;
begin
  Output := nil;
  OutSize := 0;
  ErrMsg := '';

  if (Input = nil) or (InSize < 2) then
  begin
    ErrMsg := 'no input data';
    Exit(False);
  end;
  if InSize > MaxInt then
  begin
    ErrMsg := 'input larger than 2 GB is not supported';
    Exit(False);
  end;
  if DetectFileType(Input, InSize) <> Want then
  begin
    if Want = F_JPG then
      ErrMsg := 'input is not a JPEG file'
    else
      ErrMsg := 'input is not a PJG file';
    Exit(False);
  end;

  Rd := TPjgMemoryReader.Create(Input, Integer(InSize));
  if Want = F_JPG then
    Wr := TPjgMemoryWriter.Create(Integer(InSize) div 2)
  else
    Wr := TPjgMemoryWriter.Create(Integer(InSize) * 4);
  try
    Result := RunPipeline(Want, Rd, Wr, Options, ErrMsg);
    if Result then
    begin
      N := Wr.NumBytesWritten;
      // One copy out of the growing buffer into a block the caller owns.
      GetMem(Output, N);
      if N > 0 then
        Move(Wr.DataPtr^, Output^, N);
      OutSize := N;
    end;
  finally
    Wr.Free;
    Rd.Free;
  end;
end;

function CompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean;
begin
  Result := ConvertFixed(F_JPG, Input, InSize, Output, OutSize, Options, ErrMsg);
end;

function CompressJPGEx(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertFixed(F_JPG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function CompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertFixed(F_JPG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function DecompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean;
begin
  Result := ConvertFixed(F_PJG, Input, InSize, Output, OutSize, Options, ErrMsg);
end;

function DecompressJPGEx(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertFixed(F_PJG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function DecompressJPG(Input: PByte; InSize: NativeInt;
  Output: PByte; var OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertFixed(F_PJG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function CompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean;
begin
  Result := ConvertAlloc(F_JPG, Input, InSize, Output, OutSize, Options, ErrMsg);
end;

function CompressJPGMalloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertAlloc(F_JPG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function CompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertAlloc(F_JPG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function DecompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt;
  const Options: TPackJPGOptions; out ErrMsg: string): Boolean;
begin
  Result := ConvertAlloc(F_PJG, Input, InSize, Output, OutSize, Options, ErrMsg);
end;

function DecompressJPGMalloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertAlloc(F_PJG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

function DecompressJPGAlloc(Input: PByte; InSize: NativeInt;
  out Output: PByte; out OutSize: NativeInt): Boolean;
var
  Msg: string;
begin
  Result := ConvertAlloc(F_PJG, Input, InSize, Output, OutSize,
    TPackJPGOptions.Default, Msg);
  GLastError := Msg;
end;

procedure FreePackJPGBuffer(var Buf: PByte);
begin
  if Buf <> nil then
  begin
    FreeMem(Buf);
    Buf := nil;
  end;
end;

function ConvertWithPackJPG(const Input: TBytes; out Output: TBytes;
  out ErrMsg: string): Boolean;
begin
  case DetectFileType(Input) of
    F_JPG: Result := CompressWithPackJPG(Input, Output, ErrMsg);
    F_PJG: Result := DecompressWithPackJPG(Input, Output, ErrMsg);
  else
    Output := nil;
    ErrMsg := 'unknown file type (neither JPEG nor PJG)';
    Result := False;
  end;
end;

end.
