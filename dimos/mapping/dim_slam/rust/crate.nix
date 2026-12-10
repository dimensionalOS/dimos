# One variant per cuVSLAM SDK cu_vslam_rs packages for this system. The package is the CPU-fallback SDK for the host CPU:
# nix cannot see a GPU, so sdk_variant() picks a machine's own variant.
{ lib, system, inputs, ... }:
let
  sdks = lib.mapAttrs' (name: lib.nameValuePair (lib.removePrefix "sdk-" name))
    (lib.filterAttrs (name: _: lib.hasPrefix "sdk-" name) inputs.cu-vslam-rs.packages.${system});
  linking = sdk: {
    # cu_vslam_rs's build.rs compiles its shim against this SDK.
    cu_vslam_rs = _: { CUVSLAM_SDK_DIR = sdk; };
    dim-slam-module = _: { DEP_CUVSLAM_LIB_DIR = "${sdk}/lib"; };
  };
  host = { x86_64-linux = "x86_64"; aarch64-linux = "aarch64"; }.${system};
in
{
  systems = [ "x86_64-linux" "aarch64-linux" ];
  crateOverrides = linking sdks.${host};
  variants = lib.mapAttrs (_: sdk: { crateOverrides = linking sdk; }) sdks;
}
