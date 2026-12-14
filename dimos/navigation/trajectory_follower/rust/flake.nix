{
  description = "Trajectory follower native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The sibling local planner crate it builds on (a path dependency in Cargo.toml), pinned like any shared code.
    dimos-local-planner.url = "github:dimensionalOS/dimos?dir=dimos/navigation/local_planner/rust";
    dimos-local-planner.inputs.nixpkgs.follows = "nixpkgs";
    dimos-local-planner.inputs.nix-filter.follows = "nix-filter";
    dimos-local-planner.inputs.flake-utils.follows = "flake-utils";
    dimos-local-planner.inputs.crate2nix.follows = "crate2nix";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-std_msgs-Bool = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/std_msgs/Bool.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, dimos-local-planner, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-trajectory-follower";
        here = "dimos/navigation/trajectory_follower/rust";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        # The two crates and the .lcm files at their repo-relative places, so the path dependency and messages!' dir resolve.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here} $out/dimos/navigation/local_planner
          cp -r ${own}/. $out/${here}
          cp -r ${dimos-local-planner} $out/dimos/navigation/local_planner/rust
          chmod -R u+w $out
          ${addMessages "$out/packages/dimos-core/msgs" inputs}
          ${addMessages "$out/packages/dimos-core/msgs" dimos-local-planner.inputs}
        '';
        # messages!' dir points outside a crate's folder, so these crates build from the whole src.
        wholeSrc = { ${name} = here; dimos-local-planner = "dimos/navigation/local_planner/rust"; };
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (wholeSrc ? ${crate.crateName}) { inherit src; workspace_member = wholeSrc.${crate.crateName}; };
        generated = crate2nix.tools.${system}.generatedCargoNix {
          inherit name src;
          cargoToml = "${here}/Cargo.toml";
        };

        ours = [ name "dimos-local-planner" "dimos-module" "dimos-module-macros" ];
        callWith = mode: import generated {
          inherit pkgs;
          rootFeatures = [ "module" ];
          buildRustCrateForPkgs = cratePkgs: crate:
            # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
            (cratePkgs.buildRustCrate.override {
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // { stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; }; };
            }) (crate // fromWholeSrc crate // pkgs.lib.optionalAttrs
              (mode != null && builtins.elem crate.crateName ours)
              ({
                release = false;
                extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-C" "debuginfo=0" ];
              } // pkgs.lib.optionalAttrs (mode == "lint") {
                useClippy = true;
                capLints = "forbid";
                extraRustcOpts =
                  (crate.extraRustcOpts or [ ]) ++ [ "-D" "warnings" "-C" "debuginfo=0" ];
              }));
        };
        buildOf = called:
          if called ? rootCrate then called.rootCrate.build
          else called.workspaceMembers.${name}.build;
      in {
        packages.default = buildOf (callWith null);
        packages.${name} = self.packages.${system}.default;

        packages.lint = (buildOf (callWith "lint")).override {
          runTests = true;
          testCrateFlags = [ "--list" ];
        };
        checks.lint = self.packages.${system}.lint;

        packages.tests = (buildOf (callWith "test")).override { runTests = true; };
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell { packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ]; };
      });
}
