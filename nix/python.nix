# Python interpreter + every Python dependency, built by nix from uv.lock (uv2nix).
# pyproject.toml/uv.lock stay the source of truth; nix never runs pip or creates a .venv.
{ pkgs, lib, uv2nix, pyproject-nix, pyproject-build-systems, workspaceRoot }:
let
  python = pkgs.python312;

  workspace = uv2nix.lib.workspace.loadWorkspace { inherit workspaceRoot; };

  # prefer the published wheels, same as `uv sync` does
  lockOverlay = workspace.mkPyprojectOverlay { sourcePreference = "wheel"; };

  # fixes for wheels/sdists that need something nix does not infer from the lock
  # sdists whose build system the lock does not record
  buildSystems = {
    dimos = { setuptools = [ ]; wheel = [ ]; pybind11 = [ ]; };
    pyturbojpeg = { setuptools = [ ]; };
  };
  withBuildSystem = final: prev: name: (prev.${name}).overrideAttrs (old: {
    nativeBuildInputs = (old.nativeBuildInputs or [ ]) ++ final.resolveBuildSystem buildSystems.${name};
  });
  # every python dependency of a package, transitively
  pythonDepsOf = final: name:
    let
      direct = builtins.attrNames (final.${name}.passthru.dependencies or { });
    in
    lib.unique (direct ++ lib.concatMap (pythonDepsOf final) direct);

  # cmeel wheels (pinocchio, coal, eigenpy, urdfdom, boost, ...) link each other's libraries,
  # which sit in each wheel's cmeel.prefix/lib rather than lib/
  cmeelLibs = final: prev: name: prev.${name}.overrideAttrs (old: {
    preFixup = (old.preFixup or "") + lib.concatMapStrings (dep: ''
      if [ -d ${final.${dep}}/${python.sitePackages}/cmeel.prefix/lib ]; then
        addAutoPatchelfSearchPath ${final.${dep}}/${python.sitePackages}/cmeel.prefix/lib
      fi
    '') (pythonDepsOf final name) + ''
      addAutoPatchelfSearchPath $out/${python.sitePackages}/cmeel.prefix/lib
    '';
  });
  # native libraries wheels expect from the system
  systemLibs = {
    open3d-unofficial-arm = [ pkgs.gfortran.cc.lib pkgs.zstd ];
  };

  fixups = final: prev:
    lib.mapAttrs (name: _: withBuildSystem final prev name) buildSystems
    // lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux (
      lib.genAttrs
        (builtins.filter (name: prev ? ${name}) [ "cmeel-urdfdom" "libcoal" "coal" "eigenpy" "libpinocchio" "pin" "cmeel-octomap" "cmeel-assimp" "cmeel-console-bridge" "cmeel-tinyxml2" "cmeel-qhull" "cmeel-boost" "cmeel-zlib" "proxsuite" "pin-pink" ])
        (name: cmeelLibs final prev name)
      // lib.mapAttrs (name: libs: prev.${name}.overrideAttrs (old: {
        buildInputs = (old.buildInputs or [ ]) ++ libs;
      })) (lib.filterAttrs (name: _: prev ? ${name}) systemLibs)
    )
    // {
      dimos = (withBuildSystem final prev "dimos").overrideAttrs (old: {
        # the cockpit web UI is built by deno outside nix; the sims do not serve it
        env = (old.env or { }) // { DIMOS_ALLOW_MISSING_COCKPIT = "1"; };
      });
    };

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
}
