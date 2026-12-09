{
  description = "Transport recorder for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # Every message definition, which stamp_offsets! reads, and the shared crates the macro and the session come from (path dependencies in Cargo.toml).
    dimos-messages = { url = "github:dimensionalOS/dimos?dir=dimos/messages"; flake = false; };
    dimos-module-crates = { url = "github:dimensionalOS/dimos?dir=native/rust"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, dimos-messages, dimos-module-crates, ... }:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-transport-recorder";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        here = "dimos/experimental/memory/transport_recorder";
        shared = "native/rust";
        # The crates and dimos/messages at their repo-relative places, so the path dependencies resolve and the macros crate finds the definitions.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here} $out/native
          cp -r ${own}/. $out/${here}
          cp -r ${dimos-messages} $out/dimos/messages
          cp -r ${dimos-module-crates} $out/${shared}
          chmod -R u+w $out
        '';
        # Each reads outside its own folder (dimos/messages, or a sibling crate), so they build from the whole src.
        wholeSrc = { ${name} = here; dimos-module = "${shared}/dimos-module"; dimos-module-macros = "${shared}/dimos-module-macros"; };
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (wholeSrc ? ${crate.crateName}) { inherit src; workspace_member = wholeSrc.${crate.crateName}; };
        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; cargoToml = "${here}/Cargo.toml"; };

        callWith = mode: import generated {
          inherit pkgs;
          # The binary is the package. The plain crate is the core alone.
          rootFeatures = [ "zenoh" ];
          buildRustCrateForPkgs = cratePkgs: crate:
            # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
            (cratePkgs.buildRustCrate.override {
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // { stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; }; };
            }) (crate // fromWholeSrc crate // pkgs.lib.optionalAttrs
              (mode != null && crate.crateName == name)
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

        devShells.default = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ]
            ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isDarwin [ pkgs.libiconv ];
        };
      });
}
