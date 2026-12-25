{==============================================================================
  PackJPG.State  -  Delphi port of packjpg.cpp, part 1 of 4: types and state

  Original C++ by Matthias Stirner / packJPG project (LGPL v3).
  Pascal translation: native, no DLL, single threaded.

  packjpg.cpp keeps its whole working set in about 60 THREAD_LOCAL globals.
  That is how the C++ gets thread safety: every thread gets a private copy of
  every global, which is also why the library documents that init_streams and
  the matching convert MUST run on the same thread.

  Since we are dropping multithreading, all of that collapses into one
  ordinary object: TPjgState. Every former global is a field. This is not just
  tidier - it removes the entire class of bug the original header warns about
  at length, because there is no hidden per-thread storage left to get out of
  step. Create one TPjgState per conversion, free it, done. Two conversions at
  once means two objects, with no shared mutable state between them.

  Layout of the port
    PackJPG.State  <- you are here: types, macros, state container
    PackJPG.Jpeg   -  JPEG side: header parsing, Huffman decode/encode
    PackJPG.Pjg    -  PJG side: the statistical models and predictors
    PackJPG.Codec  -  the pipeline that drives both, plus the public API

  What is deliberately not ported (CLI only, roughly 3000 lines of the
  original): initialize_options, process_ui, show_help, process_file, execute,
  get_status, progress_bar, the filename helpers (create_filename,
  unique_filename, set_extension, add_underscore, file_exists), every dump_*
  function, list_jpg, list_pjg, and the -sfth / batch threading machinery.
  None of it is reachable from the library entry points.
 ==============================================================================}
unit PackJPG.State;

{$IFDEF FPC}{$MODE DELPHI}{$H+}{$ENDIF}
{$Q-}{$R-}{$B-}
{$POINTERMATH ON}

interface

uses
  {$IFDEF FPC}SysUtils{$ELSE}System.SysUtils{$ENDIF},
  PackJPG.BitOps, PackJPG.JpegLS;

const
  { Error message buffer size. The C++ MSG_SIZE was raised from 128 to 512
    (Fix #30) because long filenames overflowed it. Pascal strings grow on
    their own, so this only matters at the C-compatible API boundary. }
  MSG_SIZE = 512;

  { Maximum components packJPG handles. Every per-component array in the
    original is [4]; this constant makes that explicit. }
  MAX_CMP = 4;

  { PJG on-disk format version. Unchanged at 40 since v4.0b - v5.0 was a
    support-policy bump, not a format break. }
  PJG_FORMAT_VERSION = 40;   // 0x28

  { JPEG coding types (the C++ jpegtype global). }
  JPEGTYPE_UNKNOWN     = 0;
  JPEGTYPE_SEQUENTIAL  = 1;
  JPEGTYPE_PROGRESSIVE = 2;

type
  { C++ struct componentInfo. QTable points into TPjgState.QTables, exactly as
    the C++ pointer does, so it must not be freed independently. }
  TComponentInfo = record
    QTable: PWord;   // quantization table
    HuffDC: Integer; // number of huffman table (DC)
    HuffAC: Integer; // number of huffman table (AC)
    SFV: Integer;    // sample factor vertical
    SFH: Integer;    // sample factor horizontal
    MBS: Integer;    // blocks in mcu
    BCV: Integer;    // block count vertical (interleaved)
    BCH: Integer;    // block count horizontal (interleaved)
    BC: Integer;     // block count (all) (interleaved)
    NCV: Integer;    // block count vertical (non interleaved)
    NCH: Integer;    // block count horizontal (non interleaved)
    NC: Integer;     // block count (all) (non interleaved)
    SID: Integer;    // statistical identity
    JID: Integer;    // jpeg internal id
  end;
  PComponentInfo = ^TComponentInfo;

  { C++ struct huffCodes }
  THuffCodes = record
    CVal: array[0..255] of Word;
    CLen: array[0..255] of Word;
    MaxEobrun: Word;
  end;
  PHuffCodes = ^THuffCodes;

  { C++ struct huffTree }
  THuffTree = record
    L: array[0..255] of Word;
    R: array[0..255] of Word;
  end;
  PHuffTree = ^THuffTree;

  { C++ struct pjg_header_info - what the sub-marker bytes before the version
    byte told us about the file. }
  TPjgHeaderInfo = record
    Version: Byte;          // version byte (>= $14) that ended the header
    ParallelFmt: Boolean;   // $01 seen: -sfth parallel component streams
    JpegLS: Boolean;        // $03 seen: pixels stored as JXL + template
    V40bFeatures: Boolean;  // $02 seen: diagonal DC ctx and later features
    HasSettings: Boolean;   // $00 seen: nois_trs/segm_cnt came from the file
    NoisTrs: array[0..MAX_CMP - 1] of Byte;
    SegmCnt: array[0..MAX_CMP - 1] of Byte;
  end;

  { Coefficient plane: one signed short per block for a given frequency. }
  PSmallIntArray = ^TSmallIntArray;
  TSmallIntArray = array[0..0] of SmallInt;

{==============================================================================
  TPjgState - every THREAD_LOCAL global from packjpg.cpp, as fields

  Buffers that the C++ malloc/frees are TBytes or dynamic arrays here, so they
  are released with the object. ResetBuffers mirrors the C++ reset_buffers().
 ==============================================================================}
  TPjgState = class
  public
    // --- error reporting (C++ errormessage / errorlevel) ---
    ErrorMessage: string;
    ErrorLevel: Integer;      // 0 = none, 1 = warning, 2 = fatal

    // --- JPEG internal tables ---
    QTables: array[0..3, 0..63] of Word;      // quantization tables
    HCodes: array[0..1, 0..3] of THuffCodes;  // huffman codes
    HTrees: array[0..1, 0..3] of THuffTree;   // huffman decoding trees
    HTSet: array[0..1, 0..3] of Byte;         // 1 if huffman table is set

    GrbgData: TBytes;   // garbage data (trailing bytes after EOI)
    HdrData: TBytes;    // header data
    HuffData: TBytes;   // huffman coded data
    Hufs: Integer;      // size of huffman data
    Hdrs: Integer;      // size of header
    Grbs: Integer;      // size of garbage

    RstP: array of Cardinal;  // restart marker positions in huffdata
    ScnP: array of Cardinal;  // scan start positions in huffdata

    // --- arithmetic-coded JPEG (SOF C9/CA/CB) ---
    JpgArithCoded: Boolean;
    ArithDcL: array[0..3] of Integer;
    ArithDcU: array[0..3] of Integer;
    ArithAcK: array[0..3] of Integer;

    // --- JPEG-LS (stubbed in this build, see PackJPG.JpegLS) ---
    JpgJpegLS: Boolean;
    JpgWasJpegLSOut: Boolean;
    JpegLSInfo: TJlsFileInfo;
    JpegLSTemplate: TBytes;
    JpegLSPixels: TBytes;

    RstC: Integer;      // count of restart markers
    ScnC: Integer;      // count of scans
    RstI: Integer;      // restart interval

    { padbit MUST be signed and MUST start at -1. In the C++ this was a bare
      char until it was found to be a real bug: char signedness is platform
      defined, so on ARM64 the -1 stored as 255, the "still unset" test never
      matched, and 255 flowed into pjg_encode_bit as a "bit" - writing far out
      of bounds in model_b, whose counts[] only ever sizes for symbols 0 and 1.
      Any input without restart markers triggered it. ShortInt here is signed
      on every platform Delphi targets, so the bug cannot reappear. }
    PadBit: ShortInt;

    RstErr: TBytes;     // number of wrong-set RST markers per scan

    // --- per-component working data (C++ [4] arrays of pointers) ---
    ZdstData: array[0..MAX_CMP - 1] of TBytes;  // zero distribution lists (7x7)
    EobxHigh: array[0..MAX_CMP - 1] of TBytes;  // eob in x direction (7x7)
    EobyHigh: array[0..MAX_CMP - 1] of TBytes;  // eob in y direction (7x7)
    ZdstXLow: array[0..MAX_CMP - 1] of TBytes;  // non-zeroes, first row
    ZdstYLow: array[0..MAX_CMP - 1] of TBytes;  // non-zeroes, first column

    { colldata[4][64]: the collection-sorted DCT coefficients, one plane per
      frequency per component. Kept as raw blocks so the hot loops can index
      with a plain pointer, like the C++ signed short*. }
    CollData: array[0..MAX_CMP - 1, 0..63] of PSmallIntArray;
    CollDataMem: array[0..MAX_CMP - 1, 0..63] of TBytes; // backing storage

    { freqscan[cmp] points either at STDSCAN or at this component's row of
      ZsrtScan - it is a pointer alias in the C++, never owned. }
    FreqScan: array[0..MAX_CMP - 1] of PByte;
    ZsrtScan: array[0..MAX_CMP - 1, 0..63] of Byte;

    // precalculated/adapted IDCT values
    AdptIdct8x8: array[0..MAX_CMP - 1, 0..8 * 8 * 8 * 8 - 1] of Integer;
    AdptIdct1x8: array[0..MAX_CMP - 1, 0..1 * 1 * 8 * 8 - 1] of Integer;
    AdptIdct8x1: array[0..MAX_CMP - 1, 0..8 * 8 * 1 * 1 - 1] of Integer;

    // --- image info ---
    CmpNfo: array[0..MAX_CMP - 1] of TComponentInfo;
    CmpC: Integer;        // component count
    ImgWidth: Integer;
    ImgHeight: Integer;
    SFHM: Integer;        // max horizontal sample factor
    SFVM: Integer;        // max vertical sample factor
    McuV: Integer;        // mcus per line
    McuH: Integer;        // mcus per column
    McuC: Integer;        // count of mcus

    // --- current scan info ---
    CsCmpC: Integer;                          // component count in this scan
    CsCmp: array[0..MAX_CMP - 1] of Integer;  // component numbers in this scan
    CsFrom: Integer;                          // band start (inclusive)
    CsTo: Integer;                            // band end (inclusive)
    CsSah: Integer;                           // succ. approximation high
    CsSal: Integer;                           // succ. approximation low

    // --- file / stream info ---
    JpgFileSize: Int64;
    PjgFileSize: Int64;
    JpegType: Integer;    // JPEGTYPE_* above
    FileType: Integer;    // F_JPG / F_PJG / F_UNK from PackJPG.Tables
    StrIn: TPjgReader;    // input stream (not owned)
    StrOut: TPjgWriter;   // output stream (not owned)

    // --- format/feature flags read from the PJG header ---
    FormatVersionRead: Byte;
    DecodedFromSfth: Boolean;      // 0x01 marker was present
    PjgUseCrossCompNow: Boolean;
    PjgUseDiagDcNow: Boolean;      // gated by the 0x02 sub-marker

    // --- compression settings ---
    AutoSet: Boolean;                             // find best settings
    NoisTrs: array[0..MAX_CMP - 1] of Byte;       // bit pattern noise threshold
    SegmCnt: array[0..MAX_CMP - 1] of Byte;       // number of segments

    { Decompression-bomb guard. The C++ default is 256 MB and is process wide;
      here it is per state object, so a caller can set a different limit per
      conversion with no locking. 0 disables the guard. }
    MaxOutputSize: Cardinal;

    constructor Create;
    destructor Destroy; override;

    { Mirrors the C++ reset_buffers(): releases every per-image buffer and
      returns the object to its just-constructed state, ready for another
      conversion. }
    procedure ResetBuffers;

    { Records an error the way the C++ snprintf(errormessage, ...) plus
      errorlevel assignment does. Returns False so callers can write
      Result := S.Fail('...') and keep the shape of the original code. }
    function Fail(const Msg: string; Level: Integer = 2): Boolean;
    function FailFmt(const Fmt: string; const Args: array of const;
      Level: Integer = 2): Boolean;

    { Allocates the coefficient planes for one component (C++ does this with
      calloc in read_jpeg / unpack_pjg). }
    procedure AllocCollData(Cmp, BlockCount: Integer);
  end;

{==============================================================================
  The packjpg.cpp macros, as inline functions

  Names kept close to the originals so the ported code reads like the C++.
 ==============================================================================}

// ENVLI(s,v): encode a value into its VLI representation.
function ENVLI(S, V: Integer): Integer; inline;

{ DEVLI(s,n): decode a VLI representation back to a value.
  The C++ carries a fix here: with s = 0 the original expression evaluated
  1 << (s-1), i.e. a shift by -1, which is undefined behaviour. With s = 0
  there are no extra bits, so the coefficient must be 0. }
function DEVLI(S, N: Integer): Integer; inline;

function E_ENVLI(S, V: Integer): Integer; inline;
function E_DEVLI(S, N: Integer): Integer; inline;

function ABSDIFF(V1, V2: Integer): Integer; inline;
function IPOS(W, V, H: Integer): Integer; inline;
function NPOS(N1, N2, P: Integer): Integer; inline;
function RoundF(V: Double): Integer; inline;

// DIV_INT: divide rounding to nearest, away from zero.
function DIV_INT(V1, V2: Integer): Integer; inline;

// B_SHORT: build a 16 bit big-endian value from two bytes.
function B_SHORT(V1, V2: Byte): Integer; inline;

function CLAMPED(L, H, V: Integer): Integer; inline;

// MAX_V(cm,bp) from the C++, needing the component's quant table.
function MaxV(QTable: PWord; Bp: Integer): Integer; inline;

implementation

uses
  PackJPG.Tables;

{==============================================================================
  Macros
 ==============================================================================}

function ENVLI(S, V: Integer): Integer;
begin
  if V > 0 then
    Result := V
  else
    Result := (V - 1) + (1 shl S);
end;

function DEVLI(S, N: Integer): Integer;
begin
  if S = 0 then
    Result := 0
  else if N >= (1 shl (S - 1)) then
    Result := N
  else
    Result := N + 1 - (1 shl S);
end;

function E_ENVLI(S, V: Integer): Integer;
begin
  Result := V - (1 shl S);
end;

function E_DEVLI(S, N: Integer): Integer;
begin
  Result := N + (1 shl S);
end;

function ABSDIFF(V1, V2: Integer): Integer;
begin
  if V1 > V2 then
    Result := V1 - V2
  else
    Result := V2 - V1;
end;

function IPOS(W, V, H: Integer): Integer;
begin
  Result := (V * W) + H;
end;

function NPOS(N1, N2, P: Integer): Integer;
begin
  Result := ((P div N1) * N2) + (P mod N1);
end;

function RoundF(V: Double): Integer;
begin
  if V < 0 then
    Result := Trunc(V - 0.5)
  else
    Result := Trunc(V + 0.5);
end;

function DIV_INT(V1, V2: Integer): Integer;
begin
  if V1 < 0 then
    Result := (V1 - (V2 shr 1)) div V2
  else
    Result := (V1 + (V2 shr 1)) div V2;
end;

function B_SHORT(V1, V2: Byte): Integer;
begin
  Result := (Integer(V1) shl 8) + Integer(V2);
end;

function CLAMPED(L, H, V: Integer): Integer;
begin
  if V < L then
    Result := L
  else if V > H then
    Result := H
  else
    Result := V;
end;

function MaxV(QTable: PWord; Bp: Integer): Integer;
var
  Q: Integer;
begin
  Q := QTable[Bp];
  if Q > 0 then
    Result := (FREQMAX[Bp] + Q - 1) div Q
  else
    Result := 0;
end;

{==============================================================================
  TPjgState
 ==============================================================================}

constructor TPjgState.Create;
begin
  inherited Create;
  ResetBuffers;
  MaxOutputSize := 256 * 1024 * 1024;  // C++ default: 256 MB, not unlimited
end;

destructor TPjgState.Destroy;
begin
  ResetBuffers;
  inherited Destroy;
end;

procedure TPjgState.ResetBuffers;
var
  I, B: Integer;
begin
  ErrorMessage := '';
  ErrorLevel := 0;

  FillChar(QTables, SizeOf(QTables), 0);
  FillChar(HCodes, SizeOf(HCodes), 0);
  FillChar(HTrees, SizeOf(HTrees), 0);
  FillChar(HTSet, SizeOf(HTSet), 0);

  GrbgData := nil;
  HdrData := nil;
  HuffData := nil;
  Hufs := 0;
  Hdrs := 0;
  Grbs := 0;

  RstP := nil;
  ScnP := nil;

  JpgArithCoded := False;
  for I := 0 to 3 do
  begin
    ArithDcL[I] := 0;
    ArithDcU[I] := 1;
    ArithAcK[I] := 5;
  end;

  JpgJpegLS := False;
  JpgWasJpegLSOut := False;
  FillChar(JpegLSInfo, SizeOf(JpegLSInfo), 0);
  JpegLSTemplate := nil;
  JpegLSPixels := nil;

  RstC := 0;
  ScnC := 0;
  RstI := 0;
  PadBit := -1;      // "not yet set" - see the field comment
  RstErr := nil;

  for I := 0 to MAX_CMP - 1 do
  begin
    ZdstData[I] := nil;
    EobxHigh[I] := nil;
    EobyHigh[I] := nil;
    ZdstXLow[I] := nil;
    ZdstYLow[I] := nil;
    FreqScan[I] := nil;
    for B := 0 to 63 do
    begin
      CollData[I, B] := nil;
      CollDataMem[I, B] := nil;
    end;
  end;
  FillChar(ZsrtScan, SizeOf(ZsrtScan), 0);

  FillChar(CmpNfo, SizeOf(CmpNfo), 0);
  CmpC := 0;
  ImgWidth := 0;
  ImgHeight := 0;
  SFHM := 0;
  SFVM := 0;
  McuV := 0;
  McuH := 0;
  McuC := 0;

  CsCmpC := 0;
  FillChar(CsCmp, SizeOf(CsCmp), 0);
  CsFrom := 0;
  CsTo := 0;
  CsSah := 0;
  CsSal := 0;

  JpgFileSize := 0;
  PjgFileSize := 0;
  JpegType := JPEGTYPE_UNKNOWN;
  FileType := F_UNK;
  StrIn := nil;
  StrOut := nil;

  FormatVersionRead := 0;
  DecodedFromSfth := False;
  PjgUseCrossCompNow := False;
  PjgUseDiagDcNow := False;

  AutoSet := True;
  for I := 0 to MAX_CMP - 1 do
  begin
    NoisTrs[I] := 6;
    SegmCnt[I] := 10;
  end;

  // The adapted IDCT tables are rebuilt by AdaptIcos before every use, so
  // there is no need to clear several megabytes here.
end;

function TPjgState.Fail(const Msg: string; Level: Integer): Boolean;
begin
  ErrorMessage := Msg;
  ErrorLevel := Level;
  Result := False;
end;

function TPjgState.FailFmt(const Fmt: string; const Args: array of const;
  Level: Integer): Boolean;
begin
  Result := Fail(Format(Fmt, Args), Level);
end;

procedure TPjgState.AllocCollData(Cmp, BlockCount: Integer);
var
  B: Integer;
begin
  for B := 0 to 63 do
  begin
    SetLength(CollDataMem[Cmp, B], BlockCount * SizeOf(SmallInt));
    if BlockCount > 0 then
    begin
      FillChar(CollDataMem[Cmp, B][0], BlockCount * SizeOf(SmallInt), 0);
      CollData[Cmp, B] := PSmallIntArray(@CollDataMem[Cmp, B][0]);
    end
    else
      CollData[Cmp, B] := nil;
  end;
end;

end.
