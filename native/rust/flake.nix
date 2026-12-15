{
  description = "The pins default.nix builds the rust workspace with";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The depth model the depth2depth cloud and R1 Pro floor prior modules embed.
    depth2depth.url = "github:jeff-hykin/depth2depth/v0.4.1";
    depth2depth.inputs.nixpkgs.follows = "nixpkgs";
    depth2depth.inputs.flake-utils.follows = "flake-utils";
    # The cuVSLAM SDKs dim_slam links. alt_support: every CUDA SDK main has, plus macOS CuMetal (sdk-metal) and the CUDA-free sdk-cpu.
    cu-vslam-rs.url = "github:jeff-hykin/cu_vslam_rs/alt_support";
    cu-vslam-rs.inputs.nixpkgs.follows = "nixpkgs";
    cu-vslam-rs.inputs.flake-utils.follows = "flake-utils";
  };

  # Nothing is built from here. default.nix reads flake.lock, and `nix flake update` moves it.
  outputs = _: { };
}
