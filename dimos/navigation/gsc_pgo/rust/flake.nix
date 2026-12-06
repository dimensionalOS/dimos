{
  description = "dimos-gsc-pgo: lidar loop closure (closure candidates + ICP) and pose graph optimization, all Rust";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/549bd84d6279f9852cae6225e372cc67fb91a4c1";
    flake-utils.url = "github:numtide/flake-utils/11707dc2f618dd54ca8739b309ec4fc024de578b";
    crate2nix = {
      url = "github:nix-community/crate2nix";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    # The sibling scan_context crate it builds on (a path dependency in Cargo.toml), pinned like any shared code.
    dimos-scan-context.url = "github:dimensionalOS/dimos/b1a2f21a555a5af511fe7dcb0c41f870814ad1b9?dir=dimos/navigation/scan_context/rust";
    dimos-scan-context.inputs.nixpkgs.follows = "nixpkgs";
    dimos-scan-context.inputs.flake-utils.follows = "flake-utils";
    dimos-scan-context.inputs.crate2nix.follows = "crate2nix";
  };

  outputs = { self, nixpkgs, flake-utils, crate2nix, dimos-scan-context, ... }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };

        clean = dir: pkgs.lib.cleanSourceWith {
          src = dir;
          filter = path: _type: !(builtins.elem (baseNameOf path) [ "target" "result" ]);
        };
        here = "navigation/gsc_pgo/rust";
        # both crates at their repo-relative places, so the scan_context path dependency resolves
        src = pkgs.runCommand "dimos-gsc-pgo-src" { } ''
          mkdir -p $out/${here} $out/navigation/scan_context
          cp -r ${clean ./.}/. $out/${here}
          cp -r ${dimos-scan-context} $out/navigation/scan_context/rust
        '';

        # crate2nix: one derivation per crate (no cargoHash); rerun `crate2nix generate` when a git dependency's ref changes.
        generated = crate2nix.tools.${system}.generatedCargoNix {
          name = "dimos-gsc-pgo";
          inherit src;
          cargoToml = "${here}/Cargo.toml";
        };
        crateOverrides = pkgs.defaultCrateOverrides;
        # mode null = release module, "lint" = clippy -D warnings, "test" = debug build; only our own crates change.
        ours = [ "dimos-gsc-pgo" "dimos-scan-context" "dimos-module" "dimos-module-macros" ];
        cargoNixWith = mode: pkgs.callPackage generated {
          buildRustCrateForPkgs = cratePkgs: crate:
            (cratePkgs.buildRustCrate.override { defaultCrateOverrides = crateOverrides; }) (crate // pkgs.lib.optionalAttrs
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
        cargoNix = cargoNixWith null;
      in {
        devShells.default = pkgs.mkShell {
          # clippy + rustfmt from the same pin as cargo, since CI runs them in this shell without rustup.
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt pkgs.pkg-config ];
        };

        packages.default = cargoNix.rootCrate.build.overrideAttrs (old: {
          meta = (old.meta or { }) // { mainProgram = "gsc-pgo"; };
        });

        packages.lint = (cargoNixWith "lint").rootCrate.build.override {
          runTests = true;
          testCrateFlags = [ "--list" ];
        };
        checks.lint = self.packages.${system}.lint;

        packages.tests = (cargoNixWith "test").rootCrate.build.override { runTests = true; };
        checks.tests = self.packages.${system}.tests;
      });
}
