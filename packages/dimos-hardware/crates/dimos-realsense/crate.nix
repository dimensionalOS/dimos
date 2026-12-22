{ pkgs, ... }:
let
  needsLibrealsense = _: {
    buildInputs = [ pkgs.librealsense ];
    nativeBuildInputs = [ pkgs.pkg-config ];
  };
in
{
  # nixpkgs builds librealsense for Linux alone.
  systems = [ "x86_64-linux" "aarch64-linux" ];
  crateOverrides = {
    realsense-sys = needsLibrealsense;
    dimos-realsense = needsLibrealsense;
  };
}
