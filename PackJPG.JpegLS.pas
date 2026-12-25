{==============================================================================
  PackJPG.JpegLS  -  Delphi port of jpegls.h / jpegls.cpp (packJPG v5.x)

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  ---------------------------------------------------------------------------
  WHY THIS UNIT IS A STUB - PLEASE READ
  ---------------------------------------------------------------------------
  jpegls.cpp is not self contained. Every one of its real code paths is a
  call into two external C libraries:

      CharLS   (charls/charls.h)  - decodes .jls to pixels and, on the way
                                    back, regenerates the exact Golomb-Rice
                                    entropy bytes
      libjxl   (jxl/encode.h,     - recompresses those pixels as lossless
                jxl/decode.h)       JPEG XL, roughly 16% smaller

  There is no way to reproduce that in Pascal without shipping charls.dll and
  jxl.dll alongside the application, which is exactly the dependency you asked
  me to get rid of.

  This is not a gap in the port. It mirrors what the original does on your
  platform: the whole feature sits behind #ifdef HAVE_JPEGLS, and the header
  states plainly that this is Linux x64 only because no MinGW builds of
  libcharls or libjxl exist for Windows. Any Windows packJPG.dll you have ever
  used was compiled with these same no-op stubs. So this unit is a faithful
  translation of the C++ !HAVE_JPEGLS branch - the code that actually runs in
  your current setup - not a simplification of it.

  WHAT THIS MEANS IN PRACTICE
    * Compressing .jpg / .jpeg: completely unaffected. JpegLSDetect returns
      False, the core takes the normal JPEG path, output is identical.
    * Compressing a .jls (JPEG-LS) file: it will not get the special
      treatment and will fail as an unsupported JPEG, same as on Windows.
    * Decompressing a .pjg: unaffected UNLESS the file was produced by a
      Linux build with JPEG-LS enabled. Those carry the 0x03 sub-marker in
      the PJG header and store a JXL blob instead of coefficients. The core
      unit will detect that marker and fail with a clear message rather than
      emitting garbage - see the note in the header decode.

  IF YOU EVER WANT THE REAL THING
    You would need Pascal bindings for the CharLS and libjxl C APIs and then
    to implement JpegLSParse / JpegLSReconstruct / JpegLSCompressJXL /
    JpegLSDecompressJXL against them. The container-template and recipe
    serialisation logic in jpegls.cpp is straightforward and portable; it is
    only the entropy coding and the JXL round trip that need the libraries.
    Say the word and I will port the portable half and stub the rest at the
    library boundary instead.
 ==============================================================================}
unit PackJPG.JpegLS;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$R-}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF};

type
  { C++ struct JlsFileInfo. Kept in full even though the stubs never populate
    it, because the core unit declares a variable of this type and passes it
    around unconditionally, exactly as packjpg.cpp does. }
  TJlsFileInfo = record
    Width: Word;
    Height: Word;
    BitsPerSample: Byte;
    ComponentCount: Byte;

    ScanCount: Byte;
    Channels: array[0..15] of Byte;

    PartCount: Cardinal;
    PartSizes: array[0..16] of Cardinal;

    EntropyLengths: array[0..15] of Cardinal;
  end;
  PJlsFileInfo = ^TJlsFileInfo;

{ ----------------------------------------------------------------------------
  Stub API - mirrors the C++ inline stubs one for one. Every function returns
  False (or does nothing) so the core compiles and runs unchanged.

  The out parameters are cleared rather than left undefined. The C++ stubs
  ignore theirs entirely, which is safe there only because every caller checks
  the False return before touching them; clearing costs nothing and means a
  caller that forgets cannot read a stale pointer.
  ---------------------------------------------------------------------------- }

function JpegLSDetect(Data: PByte; Size: NativeInt): Boolean;

function JpegLSParse(Data: PByte; Size: NativeInt;
  var Info: TJlsFileInfo;
  out TemplateBytes: PByte; out TemplateSize: NativeInt;
  out Pixels: PByte; out PixelsSize: NativeInt;
  var ErrMsg: string): Boolean;

procedure JpegLSFreeBuffers(TemplateBytes, Pixels: PByte);

function JpegLSSerializeRecipe(const Info: TJlsFileInfo;
  TemplateBytes: PByte; TemplateSize: NativeInt;
  out RecipeBlob: PByte; out RecipeSize: NativeInt;
  var ErrMsg: string): Boolean;

function JpegLSDeserializeRecipe(Data: PByte; Size: NativeInt;
  var Info: TJlsFileInfo;
  out TemplateBytes: PByte; out TemplateSize: NativeInt;
  var ErrMsg: string): Boolean;

function JpegLSCompressJXL(Pixels: PByte; PixelsSize: NativeInt;
  Width, Height: Cardinal; BitsPerSample, ComponentCount: Byte;
  out JxlBlob: PByte; out JxlSize: NativeInt;
  var ErrMsg: string): Boolean;

function JpegLSDecompressJXL(JxlBlob: PByte; JxlSize: NativeInt;
  out Pixels: PByte; out PixelsSize: NativeInt;
  out Width, Height: Cardinal; out BitsPerSample, ComponentCount: Byte;
  var ErrMsg: string): Boolean;

procedure JpegLSFreeJXLBuffers(JxlBlob, Pixels: PByte);

function JpegLSReconstruct(const Info: TJlsFileInfo;
  TemplateBytes: PByte; TemplateSize: NativeInt;
  Pixels: PByte; PixelsSize: NativeInt;
  out Output: PByte; out OutputSize: NativeInt;
  var ErrMsg: string): Boolean;

procedure JpegLSFreeOutput(Output: PByte);

{ ----------------------------------------------------------------------------
  Convenience helper - NOT part of the C++ API and NOT called by the codec.

  Same detection logic as the real jpegls_detect (SOI followed by an SOF55
  marker, FF F7, within the first 4 KB). Provided so the facade can tell the
  user "this is a JPEG-LS file, which this build does not support" instead of
  letting it fail later with a confusing marker error. Keeping it separate
  from JpegLSDetect means the codec path stays bit-identical to the C++ stub
  build.
  ---------------------------------------------------------------------------- }
function IsJpegLSStream(Data: PByte; Size: NativeInt): Boolean;

{ True when this build can actually handle JPEG-LS. Always False here; kept so
  callers can branch on it instead of hardcoding the assumption. }
function JpegLSSupported: Boolean;

const
  JPEGLS_UNSUPPORTED_MSG =
    'JPEG-LS support is not available in this build ' +
    '(requires the CharLS and libjxl libraries)';

implementation

function JpegLSSupported: Boolean;
begin
  Result := False;
end;

function JpegLSDetect(Data: PByte; Size: NativeInt): Boolean;
begin
  Result := False;
end;

function JpegLSParse(Data: PByte; Size: NativeInt;
  var Info: TJlsFileInfo;
  out TemplateBytes: PByte; out TemplateSize: NativeInt;
  out Pixels: PByte; out PixelsSize: NativeInt;
  var ErrMsg: string): Boolean;
begin
  TemplateBytes := nil;
  TemplateSize := 0;
  Pixels := nil;
  PixelsSize := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

procedure JpegLSFreeBuffers(TemplateBytes, Pixels: PByte);
begin
  // nothing was allocated
end;

function JpegLSSerializeRecipe(const Info: TJlsFileInfo;
  TemplateBytes: PByte; TemplateSize: NativeInt;
  out RecipeBlob: PByte; out RecipeSize: NativeInt;
  var ErrMsg: string): Boolean;
begin
  RecipeBlob := nil;
  RecipeSize := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

function JpegLSDeserializeRecipe(Data: PByte; Size: NativeInt;
  var Info: TJlsFileInfo;
  out TemplateBytes: PByte; out TemplateSize: NativeInt;
  var ErrMsg: string): Boolean;
begin
  TemplateBytes := nil;
  TemplateSize := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

function JpegLSCompressJXL(Pixels: PByte; PixelsSize: NativeInt;
  Width, Height: Cardinal; BitsPerSample, ComponentCount: Byte;
  out JxlBlob: PByte; out JxlSize: NativeInt;
  var ErrMsg: string): Boolean;
begin
  JxlBlob := nil;
  JxlSize := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

function JpegLSDecompressJXL(JxlBlob: PByte; JxlSize: NativeInt;
  out Pixels: PByte; out PixelsSize: NativeInt;
  out Width, Height: Cardinal; out BitsPerSample, ComponentCount: Byte;
  var ErrMsg: string): Boolean;
begin
  Pixels := nil;
  PixelsSize := 0;
  Width := 0;
  Height := 0;
  BitsPerSample := 0;
  ComponentCount := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

procedure JpegLSFreeJXLBuffers(JxlBlob, Pixels: PByte);
begin
  // nothing was allocated
end;

function JpegLSReconstruct(const Info: TJlsFileInfo;
  TemplateBytes: PByte; TemplateSize: NativeInt;
  Pixels: PByte; PixelsSize: NativeInt;
  out Output: PByte; out OutputSize: NativeInt;
  var ErrMsg: string): Boolean;
begin
  Output := nil;
  OutputSize := 0;
  ErrMsg := JPEGLS_UNSUPPORTED_MSG;
  Result := False;
end;

procedure JpegLSFreeOutput(Output: PByte);
begin
  // nothing was allocated
end;

function IsJpegLSStream(Data: PByte; Size: NativeInt): Boolean;
var
  I, Limit: NativeInt;
begin
  Result := False;
  if (Data = nil) or (Size < 4) then
    Exit;
  // SOI
  if (Data[0] <> $FF) or (Data[1] <> $D8) then
    Exit;
  // Look for SOF55 (FF F7) in the first 4 KB, same window as the original.
  // The C++ loop condition is (i + 1 < size && i < 4096), so the highest
  // index examined is 4095 - a marker starting exactly there still counts.
  Limit := Size - 2;
  if Limit > 4095 then
    Limit := 4095;
  I := 2;
  while I <= Limit do
  begin
    if (Data[I] = $FF) and (Data[I + 1] = $F7) then
      Exit(True);
    Inc(I);
  end;
end;

end.
