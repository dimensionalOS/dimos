{ pkgs, ... }:
{
  crateOverrides = {
    # usdcam's intel_tex_2 dependency ISPC-compiles its texture compression in C++; on Linux Rust's own link
    # step omits libstdc++ unless asked, which the binary (not usdcam's own lib) needs at the final link.
    # macOS links libc++ already and has no libstdc++.
    dimos-sim2-camera =
      attrs:
      pkgs.lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
        buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.stdenv.cc.cc.lib ];
        extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-lstdc++" ];
      };
  };
}
