# Builds every rust crate of the cargo workspace at the repo root.
#
#   nix build -L -f packages/dimos-core/crates <crate>              the crate's package
#   nix build -L -f packages/dimos-core/crates <crate>.<variant>    a variant its crate.nix declares
#   nix build -L -f packages/dimos-core/crates lint.<crate>         clippy over the crate and its tests
#   nix build -L -f packages/dimos-core/crates tests.<crate>        the crate's tests, run
#
# Not a flake: a flake copies its whole directory into the store before it evaluates, and the crates
# sit all over the repo. This file copies a crate's folder when that crate is built, and nothing else.
#
# A crate that needs nix inputs beyond these pins them in a flake.nix + flake.lock beside its Cargo.toml;
# its crate.nix gets them in `inputs`, on this file's nixpkgs.
#
# What only one crate needs is in a crate.nix beside its Cargo.toml, a function of
# { pkgs, lib, system, inputs, source } that returns any of:
#   systems          the systems it builds on; every system when absent
#   features         the features its package is built with, on top of its defaults
#   testFeatures     more features for its lint and tests
#   crateOverrides   buildRustCrate overrides by crate name, for it or the crates it brings in
#   variants         other builds of it by name, each with any of features, crateOverrides, pkgs and wrap
#   tests            skip (test names the build sandbox cannot run) and preRun (shell run before them)
{ system ? builtins.currentSystem }:
let
  root = ../../..;

  # A flake.lock's root inputs as the flakes they are. An input names its node, or the inputs to follow
  # from the root. An input named in `shared` is that flake instead of the lock's own pin, so a crate's
  # lock and this one build from one nixpkgs.
  flakesOf = lockFile: shared:
    let
      lock = builtins.fromJSON (builtins.readFile lockFile);
      rootInputs = lock.nodes.${lock.root}.inputs;
      nodeOf = spec:
        if builtins.isString spec then spec
        else builtins.foldl' (node: input: nodeOf lock.nodes.${node}.inputs.${input}) lock.root spec;
      sharedNodes = builtins.listToAttrs (map
        (name: { name = nodeOf rootInputs.${name}; value = shared.${name}; })
        (builtins.filter (name: shared ? ${name}) (builtins.attrNames rootInputs)));
      pinned = builtins.mapAttrs
        (key: node:
          let
            source = builtins.fetchTree node.locked;
            inputs = builtins.mapAttrs (_: spec: pinned.${nodeOf spec}) (node.inputs or { });
            outputs = (import (source.outPath + "/flake.nix")).outputs (inputs // { inherit self; });
            self = outputs // source // { inherit inputs outputs; _type = "flake"; };
          in
          sharedNodes.${key} or (if node.flake or true then self else source))
        (removeAttrs lock.nodes [ lock.root ]);
    in
    builtins.mapAttrs (_: spec: pinned.${nodeOf spec}) rootInputs;
  # What every crate builds with. A crate that needs more pins it in a flake.lock beside its Cargo.toml.
  inputs = flakesOf ./flake.lock { };

  # No config and no overlays, so nothing in the user's home reaches a build.
  pkgs = import inputs.nixpkgs { inherit system; config = { }; overlays = [ ]; };
  inherit (pkgs) lib;
  fs = lib.fileset;

  crateOf = path:
    let dir = root + "/${path}"; in rec {
      inherit path dir;
      name = (builtins.fromTOML (builtins.readFile (dir + "/Cargo.toml"))).package.name;
      # A crate under a vendor folder is third-party code: built, never linted or tested.
      vendored = builtins.elem "vendor" (lib.splitString "/" path);
      # The PyO3 bindings are maturin builds for the interpreter uv resolves, so none is built here.
      python = builtins.pathExists (dir + "/pyproject.toml");
      specifics =
        if builtins.pathExists (dir + "/crate.nix") then
          import (dir + "/crate.nix") {
            inherit pkgs lib system;
            inputs = inputs // lib.optionalAttrs (builtins.pathExists (dir + "/flake.lock")) (flakesOf (dir + "/flake.lock") inputs);
            # The crate's folder and `paths`, for a crate whose build reads outside its own folder.
            source = paths: { src = sourceOf ([ dir ] ++ paths); workspace_member = path; };
          }
        else { };
    };
  workspace = map crateOf (builtins.fromTOML (builtins.readFile (root + "/Cargo.toml"))).workspace.members;
  # The crates built here, on this system.
  crates = lib.filter
    (crate: !crate.vendored && !crate.python && builtins.elem system (crate.specifics.systems or [ system ]))
    workspace;

  # What builds leave in a crate's folder, and a crate's own pins, which only this file reads.
  leftovers = fs.unions (lib.concatMap
    (crate: map (name: crate.dir + "/${name}") (lib.filter
      (name: builtins.elem name [ "target" "build" "__pycache__" "flake.nix" "flake.lock" ] || lib.hasPrefix "result" name)
      (builtins.attrNames (builtins.readDir crate.dir))))
    workspace);
  sourceOf = paths: fs.toSource { inherit root; fileset = fs.difference (fs.unions paths) leftovers; };
  lockFiles = [ (root + "/Cargo.toml") (root + "/Cargo.lock") (root + "/crate-hashes.json") ];
  crateFiles = fs.difference (fs.unions (map (crate: crate.dir) workspace)) leftovers;
  src = sourceOf (lockFiles ++ [ crateFiles ]);

  # What crate2nix reads: the manifests and the lock as they are, and every other file as an empty one of
  # the same name. cargo needs the manifests and which target files exist, not what is in them, so an edit
  # to a source file neither runs crate2nix again nor copies the workspace again.
  manifests = sourceOf (lockFiles ++ [ (fs.fileFilter (file: file.name == "Cargo.toml") root) ]);
  outline = pkgs.runCommand "dimos-rust-outline" { } ''
    cp -r ${manifests} $out && chmod -R u+w $out
    cd $out
    ${lib.concatMapStrings
      (file: lib.optionalString (baseNameOf file != "Cargo.toml")
        "install -D /dev/null ${lib.escapeShellArg (lib.removePrefix "${toString root}/" (toString file))}\n")
      (fs.toList crateFiles)}
  '';
  generated = inputs.crate2nix.tools.${system}.generatedCargoNix { name = "dimos-rust"; src = outline; };
  # The outline holds no code, so each of our crates builds from its own folder.
  ownSource = lib.listToAttrs (map
    (crate: lib.nameValuePair crate.name (fs.toSource { root = crate.dir; fileset = fs.intersection crate.dir crateFiles; }))
    workspace);

  crateOverrides = lib.foldl' lib.attrsets.unionOfDisjoint
    {
      # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
      stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
      # Builds libjpeg-turbo from source (the `cmake` feature).
      turbojpeg-sys = attrs: { nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.cmake pkgs.nasm ]; };
      libsqlite3-sys = _: {
        buildInputs = [ pkgs.sqlite ];
        nativeBuildInputs = [ pkgs.pkg-config ];
        LIBSQLITE3_SYS_USE_PKG_CONFIG = "1";
      };
    }
    (map (crate: crate.specifics.crateOverrides or { }) crates);
  ours = map (crate: crate.name) (lib.filter (crate: !crate.vendored) workspace);

  # The package build when `mode` is null. A lint or test build compiles our own crates unoptimized, a lint build with clippy.
  buildFor = mode: overrides: cratePkgs: crate:
    (cratePkgs.buildRustCrate.override {
      defaultCrateOverrides = cratePkgs.defaultCrateOverrides // crateOverrides // overrides;
    }) (crate // lib.optionalAttrs (ownSource ? ${crate.crateName}) {
      src = ownSource.${crate.crateName};
    } // lib.optionalAttrs (mode != null && builtins.elem crate.crateName ours) ({
      release = false;
      extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-C" "debuginfo=0" ];
    } // lib.optionalAttrs (mode == "lint") {
      useClippy = true;
      capLints = "forbid";
      extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-D" "warnings" "-C" "debuginfo=0" ];
    }));

  workspaceFor = cratePkgs:
    let
      cargoNix = import generated { pkgs = cratePkgs; };
      inherit (cargoNix) internal;
      idOf = crate: cargoNix.workspaceMembers.${crate.name}.packageId;

      # Every crate resolved together, as `cargo build --workspace` does: one root that depends on all of
      # them, so a crate has one feature set, and so one derivation, whichever crate pulls it in.
      # crate2nix resolves features per crate and marks these internals unstable. flake.lock pins its version.
      resolve = { mode ? null, overrides ? { }, features ? { }, tested ? null }:
        (internal.builtRustCratesWithFeatures {
          packageId = "dimos-workspace";
          features = [ ];
          crateConfigs = internal.crates
            # The tested crate's dev-dependencies are built too.
            // lib.optionalAttrs (tested != null) (
            let crate = internal.crates.${idOf tested}; in {
              ${idOf tested} = crate // {
                dependencies = (crate.dependencies or [ ]) ++ (crate.devDependencies or [ ]);
              };
            }
          )
            // {
            dimos-workspace = {
              crateName = "dimos-workspace";
              version = "0.0.0";
              dependencies = map
                (crate: {
                  inherit (crate) name;
                  packageId = idOf crate;
                  features = (crate.specifics.features or [ ]) ++ (features.${crate.name} or [ ]);
                })
                crates;
            };
          };
          buildRustCrateForPkgsFunc = buildFor mode overrides;
          runTests = false;
        }).crates;
      unified = resolve { };

      checkOf = mode: crate:
        let
          args = { inherit mode; features.${crate.name} = crate.specifics.testFeatures or [ ]; };
          tests = crate.specifics.tests or { };
        in
        internal.crateWithTest {
          crate = (resolve args).${idOf crate};
          testCrate = (resolve (args // { tested = crate; })).${idOf crate};
          testCrateFlags =
            if mode == "lint" then [ "--list" ]
            else lib.concatMap (test: [ "--skip" test ]) (tests.skip or [ ]);
          testInputs = [ ];
          # cargo test gives a test its crate's folder, and so does this.
          testPreRun = lib.optionalString (mode == "test")
            (lib.concatStringsSep "\n" ([ "export CARGO_MANIFEST_DIR=$PWD" ] ++ lib.optional (tests ? preRun) tests.preRun));
          testPostRun = "";
        };
    in
    {
      package = crate: unified.${idOf crate};
      variant = crate: spec: (spec.wrap or lib.id) (resolve {
        overrides = spec.crateOverrides or { };
        features.${crate.name} = spec.features or [ ];
      }).${idOf crate};
      lint = checkOf "lint";
      tests = checkOf "test";
    };
  here = workspaceFor pkgs;

  byName = build: lib.listToAttrs (map (crate: lib.nameValuePair crate.name (build crate)) crates);
in
byName
  (crate: here.package crate // lib.mapAttrs
    (_: spec: (if spec ? pkgs then workspaceFor spec.pkgs else here).variant crate spec)
    (crate.specifics.variants or { }))
// {
  # Everything a build can read: the crate folders, the root manifest and its lock.
  inherit src;
  lint = byName here.lint;
  tests = byName here.tests;
}
