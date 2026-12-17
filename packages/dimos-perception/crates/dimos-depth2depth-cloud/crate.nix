# The package runs on Metal on a Mac and on the CPU elsewhere (e.g. a Pi). The tensorrt variant (Linux) runs TensorRT on an
# NVIDIA GPU, a Jetson (JetPack 6, CUDA 12.6) on aarch64 or a PC (CUDA 12.8, through the RTX 50-series) on x86_64.
{ pkgs, lib, system, inputs, ... }:
let
  nvidia = import inputs.nixpkgs {
    inherit system;
    overlays = [ ];
    # TensorRT from nixpkgs (the build sandbox can't see the host's). Its CVE flag is about
    # malicious engine files; this one only loads engines it built itself or the crate pins.
    config = lib.optionalAttrs (lib.hasSuffix "-linux" system) {
      allowUnfree = true;
      allowInsecurePredicate = pkg: lib.hasInfix "tensorrt" (pkg.name or "");
    } // lib.optionalAttrs (system == "aarch64-linux") {
      # Orin; it also makes nixpkgs pick JetPack's CUDA and TensorRT builds over the server-ARM ones.
      cudaCapabilities = [ "8.7" ];
    };
  };
  cudaPackages = if system == "aarch64-linux" then nvidia.cudaPackages_12_6 else nvidia.cudaPackages_12_8;

  # nix's glibc doesn't read ld.so.cache, so hand it the host's NVIDIA driver: JetPack's directories on a
  # Jetson, else symlinks to just the driver's libraries (a whole /usr/lib would shadow nix's own).
  withHostDriver = unwrapped: pkgs.writeShellScriptBin "depth2depth_cloud" ''
    driver=''${XDG_CACHE_HOME:-$HOME/.cache}/depth2depth/host-driver
    mkdir -p "$driver"
    for lib in /usr/lib/x86_64-linux-gnu/lib{cuda,nvidia-}*.so* /run/opengl-driver/lib/lib{cuda,nvidia-}*.so*; do
      [ -e "$lib" ] && ln -sf "$lib" "$driver/"
    done
    export LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu/tegra:$driver''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
    exec ${unwrapped}/bin/depth2depth_cloud "$@"
  '';
in
{
  crateOverrides = {
    # TensorRT references the driver's libraries (libcuda, and on a Jetson libnvdla_compiler), which the
    # sandbox lacks; they resolve at runtime from the host (see the wrapper above).
    dimos-depth2depth-cloud = attrs: lib.optionalAttrs (builtins.elem "tensorrt" (attrs.features or [ ])) {
      extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-Wl,--allow-shlib-undefined" ];
    };
    # The model it embeds, and for TensorRT CUDA + TensorRT.
    depth2depth = inputs.depth2depth.lib.crateOverride { pkgs = nvidia; inherit cudaPackages; };
  };
  variants = lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
    tensorrt = { features = [ "tensorrt" ]; wrap = withHostDriver; };
  };
}
