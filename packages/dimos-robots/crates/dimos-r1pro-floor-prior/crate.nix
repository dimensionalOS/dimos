# The package runs on Metal on a Mac and on the CPU elsewhere. The tensorrt variant (Linux) runs TensorRT on an NVIDIA GPU, as depth2depth_cloud's.
{ pkgs, lib, ... }:
let
  # As depth2depth_cloud's: nix's glibc doesn't read ld.so.cache, so hand it the host's NVIDIA driver.
  withHostDriver = unwrapped: pkgs.writeShellScriptBin "r1pro_head_depth" ''
    driver=''${XDG_CACHE_HOME:-$HOME/.cache}/depth2depth/host-driver
    mkdir -p "$driver"
    for lib in /usr/lib/x86_64-linux-gnu/lib{cuda,nvidia-}*.so* /run/opengl-driver/lib/lib{cuda,nvidia-}*.so*; do
      [ -e "$lib" ] && ln -sf "$lib" "$driver/"
    done
    export LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu/tegra:$driver''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
    exec ${unwrapped}/bin/r1pro_head_depth "$@"
  '';
in
{
  # TensorRT's driver libraries resolve at runtime from the host (see the wrapper above).
  crateOverrides.dimos-r1pro-floor-prior = attrs: lib.optionalAttrs (builtins.elem "tensorrt" (attrs.features or [ ])) {
    extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-Wl,--allow-shlib-undefined" ];
  };
  variants = lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
    tensorrt = { features = [ "tensorrt" ]; wrap = withHostDriver; };
  };
}
