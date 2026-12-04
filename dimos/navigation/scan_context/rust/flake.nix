{
  # Use `path:.` (e.g. `nix develop path:. --command cargo test`) so nix doesn't copy the whole dimos repo to the store.
  description = "dimos-scan-context: Scan Context place recognition over lidar keyframes, sending closure candidates";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/549bd84d6279f9852cae6225e372cc67fb91a4c1";
    flake-utils.url = "github:numtide/flake-utils/11707dc2f618dd54ca8739b309ec4fc024de578b";
    crate2nix = {
      url = "github:nix-community/crate2nix";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { self, nixpkgs, flake-utils, crate2nix, ... }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };

        src = pkgs.lib.cleanSourceWith {
          src = ./.;
          filter = path: _type: !(builtins.elem (baseNameOf path) [ "target" "result" ]);
        };

        # crate2nix: one derivation per crate (no cargoHash); rerun `crate2nix generate` when a git dependency's ref changes.
        generated = crate2nix.tools.${system}.generatedCargoNix {
          name = "dimos-scan-context";
          inherit src;
        };
        crateOverrides = pkgs.defaultCrateOverrides;
        # mode null = release module, "lint" = clippy -D warnings, "test" = debug build; only our own crates change.
        ours = [ "dimos-scan-context" "dimos-module" "dimos-module-macros" ];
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
          meta = (old.meta or { }) // { mainProgram = "scan-context"; };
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
