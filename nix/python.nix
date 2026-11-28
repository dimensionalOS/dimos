# Python interpreter + every Python dependency, built by nix from uv.lock (uv2nix).
# pyproject.toml/uv.lock stay the source of truth; nix never runs pip or creates a .venv.
{ pkgs, lib, uv2nix, pyproject-nix, pyproject-build-systems, workspaceRoot }:
let
  python = pkgs.python312;

  workspace = uv2nix.lib.workspace.loadWorkspace { inherit workspaceRoot; };

  # prefer the published wheels, same as `uv sync` does
  lockOverlay = workspace.mkPyprojectOverlay { sourcePreference = "wheel"; };

  # fixes for wheels/sdists that need something nix does not infer from the lock
  # sdists whose build system the lock does not record: setuptools for every package that has an
  # sdist, used when this platform has no wheel for it
  withSdist = map (p: p.name) (builtins.filter (p: p ? sdist) lockPackages);
  buildSystems = lib.genAttrs (builtins.filter (name: name != "dimos") withSdist) (_: { setuptools = [ ]; wheel = [ ]; }) // {
    dimos = { setuptools = [ ]; wheel = [ ]; pybind11 = [ ]; };
  };
  # every python dependency of a package, transitively
  pythonDepsOf = final: name:
    let
      direct = builtins.attrNames (final.${name}.passthru.dependencies or { });
    in
    lib.unique (direct ++ lib.concatMap (pythonDepsOf final) direct);

  lockPackages = (builtins.fromTOML (builtins.readFile (workspaceRoot + "/uv.lock"))).package;
  lockNames = map (p: p.name) lockPackages;

  # binary wheels link the libraries their python deps ship (torchvision -> torch/lib,
  # roboplan -> pinocchio's cmeel.prefix/lib, ...), which are not in lib/ where nix looks
  depLibs = final: name: old: lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
    # only packages with native code get autoPatchelfHook, so only they have the function
    preFixup = (old.preFixup or "") + "if declare -F addAutoPatchelfSearchPath >/dev/null; then\n" + lib.concatMapStrings (dep: ''
      for dir in ${final.${dep}}/${python.sitePackages}/*/lib ${final.${dep}}/${python.sitePackages}/*.libs; do
        if [ -d "$dir" ]; then addAutoPatchelfSearchPath "$dir"; fi
      done
    '') (pythonDepsOf final name) + ''
      for dir in $out/${python.sitePackages}/*/lib; do
        if [ -d "$dir" ]; then addAutoPatchelfSearchPath "$dir"; fi
      done
    fi
    '';
  };
  # native libraries wheels expect from the system
  systemLibs = {
    open3d-unofficial-arm = [ pkgs.gfortran.cc.lib pkgs.zstd ];
    pyaudio = [ pkgs.portaudio ];
  };

  # every lock package, with each fix that applies to it (overlay attribute names come from the
  # lock, since they cannot depend on the package set the overlay builds)
  fixups = final: prev:
    lib.genAttrs (builtins.filter (name: prev ? ${name}) lockNames) (name:
      prev.${name}.overrideAttrs (old:
        depLibs final name old
        // lib.optionalAttrs (buildSystems ? ${name} && !(lib.hasSuffix ".whl" (old.src.name or ""))) {
          nativeBuildInputs = (old.nativeBuildInputs or [ ]) ++ final.resolveBuildSystem buildSystems.${name};
        }
        // lib.optionalAttrs (pkgs.stdenv.hostPlatform.isLinux && systemLibs ? ${name}) {
          buildInputs = (old.buildInputs or [ ]) ++ systemLibs.${name};
        }
        // lib.optionalAttrs (name == "dimos") {
          # setup.py otherwise expects web assets that a deno build makes outside nix
          env = (old.env or { }) // { DIMOS_ALLOW_MISSING_COCKPIT = "1"; };
        }));

  pythonSet = (pkgs.callPackage pyproject-nix.build.packages { inherit python; }).overrideScope (
    lib.composeManyExtensions [
      pyproject-build-systems.overlays.wheel
      lockOverlay
      fixups
    ]
  );

  # the extras the mujoco sims need on top of the core deps
  extras = [ "sim" "cpu" ];

  editableOverlay = workspace.mkEditablePyprojectOverlay { root = "$REPO_ROOT"; };
  editableSet = pythonSet.overrideScope editableOverlay;
in
{
  inherit python pythonSet workspace;

  # dimos installed into a nix-built environment
  env = pythonSet.mkVirtualEnv "dimos-env" { dimos = extras; };

  # dimos and only its core deps (no extras)
  coreEnv = pythonSet.mkVirtualEnv "dimos-core-env" { dimos = [ ]; };

  # same deps, but dimos itself is imported from the checkout so edits apply without a rebuild
  editableEnv = editableSet.mkVirtualEnv "dimos-dev-env" { dimos = extras; };

  # the editable env plus the `tests` group (and the extras it pulls), for running pytest on a checkout
  testEnv = editableSet.mkVirtualEnv "dimos-test-env" { dimos = extras ++ [ "tests" ]; };
}
