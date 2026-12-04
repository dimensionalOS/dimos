{
  description = "The shared dimos crates: consumed as a git dependency, built here only to lint and test them";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix }:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};

        # dimos-module-macros embeds dimos-module's .lcm files (its build.rs reads ../../../dimos/messages), and its tests read them all.
        src = pkgs.lib.fileset.toSource {
          root = ../..;
          fileset = pkgs.lib.fileset.unions [ ./. ../../dimos/messages ];
        };

        crateOf = name:
          let
            generated = crate2nix.tools.${system}.generatedCargoNix {
              inherit name src;
              cargoToml = "native/rust/${name}/Cargo.toml";
            };
            callWith = mode: import generated {
              inherit pkgs;
              buildRustCrateForPkgs = cratePkgs: crate:
                # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                (cratePkgs.buildRustCrate.override {
                  defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                    stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                    # Its build.rs reads ../../../dimos/messages, so it builds from the whole tree rather than its own folder.
                    dimos-module-macros = _: { inherit src; workspace_member = "native/rust/dimos-module-macros"; };
                    # Its tests' messages! read any dimos/messages file, found by walking up from the crate.
                    dimos-module = _: { inherit src; workspace_member = "native/rust/dimos-module"; };
                  };
                }) (crate // pkgs.lib.optionalAttrs
                  (mode != null && pkgs.lib.hasPrefix "dimos-module" crate.crateName)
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
            lint = (buildOf (callWith "lint")).override {
              runTests = true;
              testCrateFlags = [ "--list" ];
            };
            # The Linux build sandbox has no multicast-capable interface, so the LCM loopback tests only run under plain `cargo test`.
            tests = (buildOf (callWith "test")).override { runTests = true; testCrateFlags = [ "--skip" "lcm::multicast::loopback_tests" ]; };
          };

        module = crateOf "dimos-module";
        macros = crateOf "dimos-module-macros";
      in {
        packages.lint = pkgs.linkFarmFromDrvs "dimos-module-lint" [ module.lint macros.lint ];
        packages.tests = pkgs.linkFarmFromDrvs "dimos-module-tests" [ module.tests macros.tests ];
        checks.lint = self.packages.${system}.lint;
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ];
        };
      });
}
