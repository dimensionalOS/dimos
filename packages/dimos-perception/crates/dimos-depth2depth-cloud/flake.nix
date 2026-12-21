{
  description = "The nix inputs only dimos-depth2depth-cloud builds with, beyond what every crate shares";

  inputs = {
    # Replaced by packages/dimos-core/crates' nixpkgs and flake-utils when it builds this crate, so nothing builds twice.
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    # The depth model the depth2depth cloud and R1 Pro floor prior modules embed.
    depth2depth.url = "github:jeff-hykin/depth2depth/v0.4.1";
    depth2depth.inputs.nixpkgs.follows = "nixpkgs";
    depth2depth.inputs.flake-utils.follows = "flake-utils";
  };

  # Nothing is built from here. packages/dimos-core/crates/default.nix reads flake.lock, and `nix flake update` moves it.
  outputs = _: { };
}
