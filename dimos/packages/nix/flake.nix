{
  description = "What every dimos package flake is made with: lib.package (package.nix) and the workspace pin (workspace.nix)";

  inputs = {
    # the nixpkgs native/rust/flake.lock pins, so python and the rust tools are the ones the workspace builds with
    nixpkgs.url = "github:NixOS/nixpkgs/addf7cf5f383a3101ecfba091b98d0a1263dc9b8";
    pyproject-nix.url = "github:pyproject-nix/pyproject.nix";
    pyproject-nix.inputs.nixpkgs.follows = "nixpkgs";
    # lcm-gen for the messages
    lcm.url = "github:dimensionalOS/lcm";
    lcm.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { nixpkgs, pyproject-nix, lcm, ... }: {
    lib.package = import ./package.nix { inherit nixpkgs pyproject-nix lcm; };
  };
}
