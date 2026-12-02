# Python + every dependency, built by nix from uv.lock (uv2nix); extras: sim + cpu for the mujoco sims, gpu ones for CUDA
{ pkgs, lib, uv2nix, pyproject-nix, pyproject-build-systems, workspaceRoot, extras ? [ "sim" "cpu" ] }:
let
  # the version in .python-version, the one uv uses
  python = pkgs."python${lib.replaceStrings [ "." ] [ "" ] (lib.trim (builtins.readFile (workspaceRoot + "/.python-version")))}";

  workspace = uv2nix.lib.workspace.loadWorkspace { inherit workspaceRoot; };

  # prefer the published wheels, same as `uv sync` does
  lockOverlay = workspace.mkPyprojectOverlay { sourcePreference = "wheel"; };

  # the lock doesn't record sdists' build systems: setuptools for any built from an sdist
  withSdist = map (p: p.name) (builtins.filter (p: p ? sdist) lockPackages);
  buildSystems = lib.genAttrs (builtins.filter (name: name != "dimos") withSdist) (_: { setuptools = [ ]; wheel = [ ]; }) // {
    dimos = lib.genAttrs (map (req: builtins.head (builtins.match "([A-Za-z0-9_.-]+).*" req)) dimosPyproject.build-system.requires) (_: [ ]);
  };
  # every python dependency of a package, transitively
  pythonDepsOf = final: name:
    let
      direct = builtins.attrNames (final.${name}.passthru.dependencies or { });
    in
    lib.unique (direct ++ lib.concatMap (pythonDepsOf final) direct);

  dimosPyproject = builtins.fromTOML (builtins.readFile (workspaceRoot + "/pyproject.toml"));
  lockPackages = (builtins.fromTOML (builtins.readFile (workspaceRoot + "/uv.lock"))).package;
  lockNames = map (p: p.name) lockPackages;
  lockPackage = name: lib.findFirst (p: p.name == name) { } lockPackages;

  # wheels link libraries their python deps ship (e.g. torchvision -> torch/lib), outside nix's lib/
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
  } // lib.optionalAttrs (pkgs.stdenv.hostPlatform.isDarwin && lib.any (dep: lib.hasPrefix "cmeel" dep.name) (lockPackage name).dependencies or [ ]) {
    # cmeel wheels (pin, eigenpy, coal) find each other's dylibs in one shared cmeel.prefix/lib, which nix splits per package
    postFixup = (old.postFixup or "") + ''
      find $out \( -name '*.so' -o -name '*.dylib' \) -type f | while read -r file; do
        changed=""
        for dir in ${lib.concatMapStringsSep " " (dep: "${final.${dep}}/${python.sitePackages}/cmeel.prefix/lib") (pythonDepsOf final name)}; do
          # fails (and is skipped) for files that aren't Mach-O
          if [ -d "$dir" ] && install_name_tool -add_rpath "$dir" "$file" 2>/dev/null; then changed=1; fi
        done
        if [ -n "$changed" ]; then ${pkgs.darwin.sigtool}/bin/codesign -f -s - "$file"; fi
      done
    '';
  };
  so = pkgs.stdenv.hostPlatform.extensions.sharedLibrary;
  # patches for libraries loaded by name (ctypes), which nix can't see, and files copied out of the store
  dlopenPatches = {
    # its include/ copy keeps the store's read-only modes, so a later rmtree fails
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
  # their py3-none-any wheel lacks the native library, so take this platform's wheel from the lock
  platformWheelPackages = [ "wasmtime" ];
  platformPattern = {
    "aarch64-linux" = ".*-manylinux[^-]*_aarch64[.]whl"; "x86_64-linux" = ".*-manylinux[^-]*_x86_64[.]whl";
    "aarch64-darwin" = ".*-macosx_[^-]*_arm64[.]whl"; "x86_64-darwin" = ".*-macosx_[^-]*_x86_64[.]whl";
  }.${pkgs.stdenv.hostPlatform.system};
  platformWheel = name:
    let
      wheels = (lib.findFirst (p: p.name == name) null lockPackages).wheels;
      wheel = lib.findFirst (w: builtins.match platformPattern w.url != null) null wheels;
    in
    if wheel == null then throw "uv.lock has no ${pkgs.stdenv.hostPlatform.system} wheel for ${name}"
    else pkgs.fetchurl { inherit (wheel) url; hash = wheel.hash; name = baseNameOf wheel.url; };
  systemLibs = {
    open3d-unofficial-arm = [ pkgs.gfortran.cc.lib pkgs.zstd ];
    # the x86_64 wheel ships an optional TBB threading layer
    numba = [ pkgs.tbb ];
    open3d = [ pkgs.systemdLibs ];
    nvidia-cufile-cu12 = [ pkgs.rdma-core ];
  };
  # sdists that compile against a C library, on every platform
  buildLibs = {
    pyaudio = [ pkgs.portaudio ];
  };
  # optional parts that link libraries from elsewhere: open3d's torch ops and the machine's CUDA driver
  ignoreMissingLibs = {
    torch = [ "libcuda.so.1" ];
    open3d = [ "libtorch.so" "libtorch_cpu.so" "libtorch_cuda.so" "libc10.so" "libc10_cuda.so" "libcudart.so.12" ];
  };

  # every lock package with its fixes (names come from the lock: an overlay can't read the set it builds)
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
        // lib.optionalAttrs (buildLibs ? ${name}) {
          buildInputs = (old.buildInputs or [ ]) ++ buildLibs.${name};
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

  # DIMOS_-prefixed so the checkout path survives dimos's env scrubbing in child processes
  editableOverlay = workspace.mkEditablePyprojectOverlay { root = "$DIMOS_REPO_ROOT"; };
  editableSet = pythonSet.overrideScope editableOverlay;
in
{
  inherit python pythonSet workspace;

  # dimos installed into a nix-built environment; mainProgram lets `nix run .#dimos` find bin/dimos
  env = (pythonSet.mkVirtualEnv "dimos-env" { dimos = extras; }).overrideAttrs (old: {
    meta = (old.meta or { }) // { mainProgram = "dimos"; };
  });

  # a `nix develop` env from a spec ({ dimos = [ extras/groups ]; other-package = [ ]; }); dimos is imported from the checkout so edits apply without a rebuild
  devEnv = name: spec: editableSet.mkVirtualEnv "dimos-${name}-env" spec;
}
