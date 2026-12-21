{
  description = "The pins default.nix builds the rust workspace with";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
  };

  # Nothing is built from here. default.nix reads flake.lock, and `nix flake update` moves it.
  outputs = _: { };
}
