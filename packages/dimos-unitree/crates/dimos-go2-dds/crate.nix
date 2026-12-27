{ pkgs, ... }:
let
  # The vendored cyclonedds-sys binds nixpkgs' cyclonedds (bindgen) instead of cloning and building its own.
  cyclonedds = attrs: {
    nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.rustPlatform.bindgenHook ];
    buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.cyclonedds ];
    preConfigure = ''
      export CYCLONEDDS_LIB_DIR=${pkgs.cyclonedds}/lib
      export CYCLONEDDS_INCLUDE_DIR=${pkgs.cyclonedds}/include
    '';
  };
in
{
  systems = [ "x86_64-linux" "aarch64-linux" ];
  crateOverrides = {
    cyclonedds-sys = cyclonedds;
    dimos-go2-dds = cyclonedds;
  };
}
