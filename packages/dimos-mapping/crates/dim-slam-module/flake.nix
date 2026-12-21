{
  description = "The nix inputs only dim-slam-module builds with, beyond what every crate shares";

  inputs = {
    # Replaced by packages/dimos-core/crates' nixpkgs and flake-utils when it builds this crate, so nothing builds twice.
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    # The cuVSLAM SDKs dim_slam links. alt_support: every CUDA SDK main has, plus macOS CuMetal (sdk-metal) and the CUDA-free sdk-cpu.
    cu-vslam-rs.url = "github:jeff-hykin/cu_vslam_rs/alt_support";
    cu-vslam-rs.inputs.nixpkgs.follows = "nixpkgs";
    cu-vslam-rs.inputs.flake-utils.follows = "flake-utils";
  };

  # Nothing is built from here. packages/dimos-core/crates/default.nix reads flake.lock, and `nix flake update` moves it.
  outputs = _: { };
}
