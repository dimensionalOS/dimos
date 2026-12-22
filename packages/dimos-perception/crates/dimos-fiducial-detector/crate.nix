{ pkgs, ... }:
{
  crateOverrides = {
    # buildRustCrate names its build-script metadata DEP_FFMPEG_SYS_NEXT_*, ffmpeg-next reads
    # DEP_FFMPEG_* (the crate's links = "ffmpeg"), so the FFmpeg version reaches it under that name.
    ffmpeg-sys-next = _: {
      nativeBuildInputs = [ pkgs.pkg-config pkgs.rustPlatform.bindgenHook ];
      buildInputs = [ pkgs.ffmpeg-headless ];
      postConfigure = ''
        sed -i -e '/DEP_FFMPEG_SYS_NEXT_[0-9]/d' -e 's/DEP_FFMPEG_SYS_NEXT_/DEP_FFMPEG_/' target/env
      '';
    };
  };
}
