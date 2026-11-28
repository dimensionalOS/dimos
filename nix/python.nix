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
      for dir in ${final.${dep}}/${python.sitePackages}/*/lib ${final.${dep}}/${python.sitePackages}/*/*/lib ${final.${dep}}/${python.sitePackages}/*.libs; do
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
  # source patches for things nix changes under a package: libraries it dlopens by name (ctypes),
  # which nix's library search never sees, and files it copies out of the read-only store
  so = pkgs.stdenv.hostPlatform.extensions.sharedLibrary;
  dlopenPatches = {
    # copies its include/ out of the (read-only) store keeping the modes, so a later rmtree of
    # the generated output fails for a non-root user
    dimos-cdrgen = ''
      substituteInPlace $out/${python.sitePackages}/dimos_cdrgen/cpp.py --replace-fail \
        'shutil.copytree(Path(__file__).parent / "include", output / "include", dirs_exist_ok=True)' \
        'shutil.copytree(Path(__file__).parent / "include", output / "include", dirs_exist_ok=True, copy_function=shutil.copyfile); [p.chmod(p.stat().st_mode | 0o200) for p in [output / "include", *(output / "include").rglob("*")]]'
    '';
    soundfile = lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
      substituteInPlace $out/${python.sitePackages}/soundfile.py --replace-fail \
        "_explicit_libname = 'libsndfile.so'" \
        "_explicit_libname = '${pkgs.libsndfile.out}/lib/libsndfile.so'"
    '';
    sounddevice = lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
      substituteInPlace $out/${python.sitePackages}/sounddevice.py --replace-fail \
        "from ctypes.util import find_library as _find_library" \
        "from ctypes.util import find_library as _ctypes_find_library
      _find_library = lambda name: '${pkgs.portaudio}/lib/libportaudio${so}' if name == 'portaudio' else _ctypes_find_library(name)"
    '';
    pyturbojpeg = ''
      substituteInPlace $out/${python.sitePackages}/turbojpeg.py --replace-fail \
        "for lib_path in DEFAULT_LIB_PATHS[platform.system()]:" \
        "for lib_path in ['${pkgs.libjpeg_turbo.out}/lib/libturbojpeg${so}'] + DEFAULT_LIB_PATHS[platform.system()]:"
    '';
  };
  # wheels whose py3-none-any build has no native library, which the wheel picker still prefers
  # over the platform one: use this platform's manylinux/macosx wheel from the lock
  platformWheelPackages = [ "wasmtime" ];
  platformTag = {
    "aarch64-linux" = "manylinux2014_aarch64"; "x86_64-linux" = "manylinux1_x86_64";
    "aarch64-darwin" = "macosx_11_0_arm64"; "x86_64-darwin" = "macosx_10_13_x86_64";
  }.${pkgs.stdenv.hostPlatform.system};
  platformWheel = name:
    let
      wheels = (lib.findFirst (p: p.name == name) null lockPackages).wheels;
      wheel = lib.findFirst (w: lib.hasInfix platformTag w.url) null wheels;
    in
    pkgs.fetchurl { inherit (wheel) url; hash = wheel.hash; name = baseNameOf wheel.url; };
  systemLibs = {
    open3d-unofficial-arm = [ pkgs.gfortran.cc.lib pkgs.zstd ];
    pyaudio = [ pkgs.portaudio ];
    # the x86_64 wheel ships an optional TBB threading layer
    numba = [ pkgs.tbb ];
    open3d = [ pkgs.systemdLibs ];
    nvidia-cufile-cu12 = [ pkgs.rdma-core ];
  };
  # optional parts of a wheel that link libraries it does not depend on: open3d's torch ops
  # (loaded only with torch), and the CUDA driver's own libraries, which come from the machine
  ignoreMissingLibs = {
    torch = [ "libcuda.so.1" ];
    open3d = [ "libtorch.so" "libtorch_cpu.so" "libtorch_cuda.so" "libc10.so" "libc10_cuda.so" "libcudart.so.12" ];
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
        // lib.optionalAttrs (ignoreMissingLibs ? ${name}) {
          autoPatchelfIgnoreMissingDeps = ignoreMissingLibs.${name};
        }
        // lib.optionalAttrs (dlopenPatches ? ${name}) {
          postInstall = (old.postInstall or "") + dlopenPatches.${name};
        }
        // lib.optionalAttrs (builtins.elem name platformWheelPackages) {
          src = platformWheel name;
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

  # the editable install finds the checkout through this variable at import time; DIMOS_-prefixed
  # so it survives dimos's env scrubbing when it starts child processes
  editableOverlay = workspace.mkEditablePyprojectOverlay { root = "$DIMOS_REPO_ROOT"; };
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
