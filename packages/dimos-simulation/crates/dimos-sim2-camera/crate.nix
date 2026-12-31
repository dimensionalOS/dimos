{ pkgs, ... }:
{
  crateOverrides = {
    # usdcam's intel_tex_2 dependency ISPC-compiles its texture compression in C++; Rust's own link step
    # omits libstdc++ unless asked, which the binary (not usdcam's own lib) needs at the final link.
    dimos-sim2-camera = attrs: {
      buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.stdenv.cc.cc.lib ];
      extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-lstdc++" ];
    };
  };
}
