library packjpg_dll;

{ Important note about DLL memory management: ShareMem must be the
  first unit in your library's USES clause AND your project's (select
  Project-View Source) USES clause if your DLL exports any procedures or
  functions that pass strings as parameters or function results. This
  applies to all strings passed to and from your DLL--even those that
  are nested in records and classes. ShareMem is the interface unit to
  the BORLNDMM.DLL shared memory manager, which must be deployed along
  with your DLL. To avoid using BORLNDMM.DLL, pass string information
  using PChar or ShortString parameters.

  Important note about VCL usage: when this DLL will be implicitly
  loaded and this DLL uses TWicImage / TImageCollection created in
  any unit initialization section, then Vcl.WicImageInit must be
  included into your library's USES clause. }

uses
  System.SysUtils,
  System.Classes,
  PackJPG.AriCoder in 'PackJPG.AriCoder.pas',
  PackJPG.BitOps in 'PackJPG.BitOps.pas',
  PackJPG.DCT in 'PackJPG.DCT.pas',
  PackJPG.Huffman in 'PackJPG.Huffman.pas',
  PackJPG.JpegCodec in 'PackJPG.JpegCodec.pas',
  PackJPG.JpegHeader in 'PackJPG.JpegHeader.pas',
  PackJPG.JpegIO in 'PackJPG.JpegIO.pas',
  PackJPG.JpegLS in 'PackJPG.JpegLS.pas',
  PackJPG in 'PackJPG.pas',
  PackJPG.PjgDecode in 'PackJPG.PjgDecode.pas',
  PackJPG.PjgEncode in 'PackJPG.PjgEncode.pas',
  PackJPG.Predict in 'PackJPG.Predict.pas',
  PackJPG.State in 'PackJPG.State.pas',
  PackJPG.Tables in 'PackJPG.Tables.pas';

{$R *.res}


exports CompressJPGMalloc,FreePackJPGBuffer,DecompressJPGMalloc,CompressJPGEx,DecompressJPGEx;

begin


end.
