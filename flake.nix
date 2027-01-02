{
  description = "Project dev environment as Nix shell + DockerTools layered image";

  inputs = {
    nixpkgs.url      = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url  = "github:numtide/flake-utils";
    lib.url          = "github:jeff-hykin/quick-nix-toolkits";
    lib.inputs.flakeUtils.follows = "flake-utils";
    xome.url         = "github:jeff-hykin/xome";
    xome.inputs.nixpkgs.follows    = "nixpkgs";
    xome.inputs.flake-utils.follows = "flake-utils";
    diagon.url       = "github:petertrotman/nixpkgs/Diagon";
    # nixpkgs' lcm does not build on darwin, and the C++ native module flakes
    # already take it from here.
    lcm-extended.url = "github:jeff-hykin/lcm_extended";
    lcm-extended.inputs.nixpkgs.follows = "nixpkgs";
    lcm-extended.inputs.flake-utils.follows = "flake-utils";
    # Python and its packages come from uv.lock, built by nix
    pyproject-nix.url = "github:pyproject-nix/pyproject.nix";
    pyproject-nix.inputs.nixpkgs.follows = "nixpkgs";
    uv2nix.url = "github:pyproject-nix/uv2nix";
    uv2nix.inputs.pyproject-nix.follows = "pyproject-nix";
    uv2nix.inputs.nixpkgs.follows = "nixpkgs";
    pyproject-build-systems.url = "github:pyproject-nix/build-system-pkgs";
    pyproject-build-systems.inputs.pyproject-nix.follows = "pyproject-nix";
    pyproject-build-systems.inputs.uv2nix.follows = "uv2nix";
    pyproject-build-systems.inputs.nixpkgs.follows = "nixpkgs";
  };

  outputs = { self, nixpkgs, flake-utils, lib, xome, diagon, lcm-extended, pyproject-nix, uv2nix, pyproject-build-systems, ... }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };
        # Python + every dependency, built by nix from uv.lock (uv2nix)
        py = let
          lib = pkgs.lib;
          workspaceRoot = ./.;
          # the version in .python-version, the one uv uses
          python = pkgs."python${lib.replaceStrings [ "." ] [ "" ] (lib.trim (builtins.readFile (workspaceRoot + "/.python-version")))}";

          workspace = uv2nix.lib.workspace.loadWorkspace { inherit workspaceRoot; };

          # prefer the published wheels, same as `uv sync` does
          lockOverlay = workspace.mkPyprojectOverlay { sourcePreference = "wheel"; };

          # the lock doesn't record sdists' build systems: setuptools for any built from an sdist
          withSdist = map (p: p.name) (builtins.filter (p: p ? sdist) lockPackages);
          buildSystems = lib.genAttrs withSdist (_: { setuptools = [ ]; wheel = [ ]; });
          # every python dependency of a package, transitively, with those of the extras it asks for (torch -> cuda-toolkit[cudart] -> nvidia-cuda-runtime-cu12)
          pythonDepsOf = final: name:
            let
              depsOf = name: extras:
                let
                  passthru = final.${name}.passthru;
                  direct = lib.zipAttrsWith (_: lib.concatLists) ([ (passthru.dependencies or { }) ] ++ map (extra: passthru.optional-dependencies.${extra} or { }) extras);
                in
                lib.unique (builtins.attrNames direct ++ lib.concatLists (lib.mapAttrsToList depsOf direct));
            in
            depsOf name [ ];

          lock = builtins.fromTOML (builtins.readFile (workspaceRoot + "/uv.lock"));
          lockPackages = lock.package;
          lockNames = map (p: p.name) lockPackages;
          lockPackage = name: lib.findFirst (p: p.name == name) { } lockPackages;

          # wheels link libraries their python deps ship (e.g. torchvision -> torch/lib), outside nix's lib/
          depLibs = final: name: old: lib.optionalAttrs pkgs.stdenv.hostPlatform.isLinux {
            # only packages with native code get autoPatchelfHook, so only they have the function
            preFixup = (old.preFixup or "") + ''
              if declare -F addAutoPatchelfSearchPath >/dev/null; then
                # Keep the dependency paths in a file: large packages exceed Linux's
                # per-environment-variable limit if the whole list is in preFixup.
                while IFS= read -r site; do
                  for dir in "$site"/*/lib "$site"/*/*/lib "$site"/*.libs; do
                    if [ -d "$dir" ]; then addAutoPatchelfSearchPath "$dir"; fi
                  done
                done < ${pkgs.writeText "${name}-python-sites" (lib.concatMapStrings (dep: "${final.${dep}}/${python.sitePackages}\n") (pythonDepsOf final name))}
                for dir in $out/${python.sitePackages}/*/lib; do
                  if [ -d "$dir" ]; then addAutoPatchelfSearchPath "$dir"; fi
                done
              fi
            '';
          } // lib.optionalAttrs pkgs.stdenv.hostPlatform.isDarwin {
            postFixup = (old.postFixup or "")
              # cmeel wheels (pin, eigenpy, coal) find each other's dylibs in one shared cmeel.prefix/lib, which nix splits per package
              + lib.optionalString (lib.any (dep: lib.hasPrefix "cmeel" dep.name) (lockPackage name).dependencies or [ ]) ''
              find $out \( -name '*.so' -o -name '*.dylib' \) -type f | while read -r file; do
                changed=""
                for dir in ${lib.concatMapStringsSep " " (dep: "${final.${dep}}/${python.sitePackages}/cmeel.prefix/lib") (pythonDepsOf final name)}; do
                  # fails (and is skipped) for files that aren't Mach-O
                  if [ -d "$dir" ] && install_name_tool -add_rpath "$dir" "$file" 2>/dev/null; then changed=1; fi
                done
                if [ -n "$changed" ]; then ${pkgs.darwin.sigtool}/bin/codesign -f -s - "$file"; fi
              done
            ''
              # a wheel's @loader_path link into a dependency's folder (drake's ../../mosek/libmosek64.dylib) points at nothing
              # once nix gives each package its own store path, so it's pointed at that dependency's copy
              + lib.optionalString (pythonDepsOf final name != [ ]) ''
              site=$out/${python.sitePackages}
              find $out \( -name '*.so' -o -name '*.dylib' \) -type f | while read -r file; do
                changed=""
                for ref in $(otool -L "$file" 2>/dev/null | awk 'NR > 1 && $1 ~ /^@loader_path\// { print $1 }'); do
                  target="$(dirname "$file")/''${ref#@loader_path/}"
                  if [ -e "$target" ]; then continue; fi
                  under_site=$(realpath -m --relative-to="$site" "$target")
                  for dep_site in ${lib.concatMapStringsSep " " (dep: "${final.${dep}}/${python.sitePackages}") (pythonDepsOf final name)}; do
                    if [ -e "$dep_site/$under_site" ]; then
                      install_name_tool -change "$ref" "$dep_site/$under_site" "$file"
                      changed=1
                      break
                    fi
                  done
                done
                if [ -n "$changed" ]; then ${pkgs.darwin.sigtool}/bin/codesign -f -s - "$file"; fi
              done
            '';
          };
          # this platform's wheel of a package, from the lock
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
          # what the aggregator's entries for a python package (its `forPython`) add to its build
          pythonFixes = name: old:
            let
              entries = aggregation.getAll { filterIn = (each: builtins.elem name (each.vals.forPython or [ ])); attrPath = [ ]; };
              all = key: lib.concatMap (vals: lib.toList (vals.${key} or [ ])) entries;
            in
            lib.optionalAttrs (all "pythonLib" != [ ]) { buildInputs = (old.buildInputs or [ ]) ++ all "pythonLib"; }
            // lib.optionalAttrs (all "ignoreMissingLibs" != [ ]) { autoPatchelfIgnoreMissingDeps = all "ignoreMissingLibs"; }
            // lib.optionalAttrs (all "postInstall" != [ ]) { postInstall = (old.postInstall or "") + lib.concatStrings (all "postInstall"); }
            // lib.optionalAttrs (lib.any (vals: vals.platformWheel or false) entries) { src = platformWheel name; }
            // lib.optionalAttrs (all "buildEnv" != [ ]) { env = (old.env or { }) // lib.foldl' (a: b: a // b) { } (all "buildEnv"); };

          # every lock package with its fixes (names come from the lock: an overlay can't read the set it builds)
          fixups = final: prev:
            lib.genAttrs (builtins.filter (name: prev ? ${name}) lockNames) (name:
              prev.${name}.overrideAttrs (old:
                depLibs final name old
                // lib.optionalAttrs (buildSystems ? ${name} && !(lib.hasSuffix ".whl" (old.src.name or ""))) {
                  nativeBuildInputs = (old.nativeBuildInputs or [ ]) ++ final.resolveBuildSystem buildSystems.${name};
                }
                // pythonFixes name old));

          # core is built from its own folder, and its build hook reads the message definitions next to it: put them where an sdist has them
          coreMessages = final: prev: {
            dimos-core = prev.dimos-core.overrideAttrs (old: {
              postPatch = (old.postPatch or "") + "cp -r ${workspaceRoot + "/packages/dimos-core/msgs"} msgs\n";
            });
          };

          # robots is built from its own folder too, and its build hook copies the M20 controller's configuration out of the crate: put it where an sdist has it
          robotsControllerConfig = final: prev: {
            dimos-robots = prev.dimos-robots.overrideAttrs (old: {
              postPatch = (old.postPatch or "") + "cp ${workspaceRoot + "/packages/dimos-robots/crates/dimos-m20-controller/m20_controller.toml"} dimos/simulation/m20_policy_sim/m20_controller.toml\n";
            });
          };

          # the newest macOS a locked arm64 wheel targets (drake's is macosx_15_0): pyproject-nix skips wheels newer than the SDK
          # so the shell's minimum macOS rises with uv.lock: a locked macosx_26_0 wheel would make it need macOS 26
          newestMacos = lib.foldl' (latest: version: if lib.versionOlder latest version then version else latest) "11.0" (lib.concatMap (package:
            lib.concatMap (wheel: let matched = builtins.match ".*-macosx_([0-9]+)_([0-9]+)_arm64[.]whl" wheel.url; in
              lib.optional (matched != null) "${builtins.elemAt matched 0}.${builtins.elemAt matched 1}") (package.wheels or [ ])) lockPackages);
          stdenv = if pkgs.stdenv.hostPlatform.isDarwin
            then pkgs.stdenv.override { targetPlatform = pkgs.stdenv.targetPlatform // { darwinSdkVersion = newestMacos; }; }
            else pkgs.stdenv;
          # web is built from its own folder too, and its build hook puts the relay of the repository root into the wheel
          webRelay = final: prev: {
            dimos-web = prev.dimos-web.overrideAttrs (old: {
              postPatch = (old.postPatch or "") + "cp -r ${workspaceRoot + "/web"} web\n";
            });
          };

          pythonSet = (pkgs.callPackage pyproject-nix.build.packages { inherit python stdenv; }).overrideScope (
            lib.composeManyExtensions [
              pyproject-build-systems.overlays.wheel
              lockOverlay
              fixups
              coreMessages
              webRelay
              robotsControllerConfig
            ]
          );

          # dimos-astar is compiled: an editable install would look for the extension in the checkout, where nothing builds it
          # the root, `workspace`, is no package: it only names what the environment holds
          editableMembers = lib.subtractLists [ "dimos-astar" "workspace" ] lock.manifest.members;
          # DIMOS_-prefixed so the checkout path survives dimos's env scrubbing in child processes
          editableOverlay = workspace.mkEditablePyprojectOverlay { root = "$DIMOS_REPO_ROOT"; members = editableMembers; };
          # these members build with hatchling, whose editable build imports editables
          editablesOverlay = final: prev: lib.genAttrs editableMembers (name:
            prev.${name}.overrideAttrs (old: {
              nativeBuildInputs = old.nativeBuildInputs ++ final.resolveBuildSystem { editables = [ ]; };
            }));
          # an editable member takes its requirements from its pyproject.toml, not from the lock. dimos-unitree caps
          # opencv-python there, which the workspace overrides away: contrib holds the same cv2
          opencvAlias = final: prev: { opencv-python = final.opencv-contrib-python; };
          editableSet = pythonSet.overrideScope (lib.composeManyExtensions [ editableOverlay editablesOverlay opencvAlias ]);
        in
        {
          inherit python pythonSet workspace lock;

          # every package but the models (PyTorch) and the viewer in a nix-built environment; mainProgram lets `nix run .#dimos` find bin/dimos
          env = (pythonSet.mkVirtualEnv "dimos-env" cliSpec).overrideAttrs (old: {
            meta = (old.meta or { }) // { mainProgram = "dimos"; };
          });
          go2Env = pythonSet.mkVirtualEnv "dimos-go2-env" go2Spec;

          # a `nix develop` env from a spec ({ package = [ extras/groups ]; other-package = [ ]; }); dimos is imported from the checkout so edits apply without a rebuild
          devEnv = name: spec: editableSet.mkVirtualEnv "dimos-${name}-env" spec;
        };
        # python envs for the dev shells: `nix develop` gets the application (on CPU) + tests + lint
        devEnvs = {
          default = py.devEnv "dev" { workspace = [ "tests" "lint" ]; app = [ "cpu" "scene" ]; };
          core = py.devEnv "core" { dimos-core = [ ]; };
          sim = py.devEnv "sim" go2Spec;
          go2 = py.devEnv "go2" go2Spec;
        };
        # the Go2 and the packages it requires, with ONNX Runtime for its simulated policy: no models, no rerun
        # and no speech to text, small enough for the browser. The application would bring PyTorch
        go2Spec = { dimos-unitree = [ "onnx" ]; };
        # what `nix run .#dimos` lists and runs. The application is not in it: it requires the models
        cliSpec = lib.genAttrs (lib.subtractLists [ "app" "workspace" "dimos-models" "dimos-visualization" ] py.lock.manifest.members) (_: [ ]) // go2Spec;

        # `dimos-sim <blueprint> [args]`: a MuJoCo sim from a nix-built env; each data archive is its own store path
        # archives: the sha256 of each archive's .tar.gz by its name; the first 32 digits are the hash in the code's get_data("<hash>/<name>")
        simApp = { env, archives }: let
          python = py.python;
          # from the data bucket, unpacked below its hash, which is the layout DIMOS_DATA_DIR reads
          unpacked = name: sha256:
            let
              hash = builtins.substring 0 32 sha256;
              archive = pkgs.fetchurl { url = "https://dimos-data.s3.us-east-2.amazonaws.com/${hash}.tar.gz"; inherit sha256; };
            in
            {
              name = hash;
              path = pkgs.runCommand "dimos-data-${name}" { } ''
                mkdir -p $out
                tar -xzf ${archive} -C $out
              '';
            };

          data = pkgs.linkFarm "dimos-sim-data" (pkgs.lib.mapAttrsToList unpacked archives);
        in
        pkgs.writeShellApplication {
          name = "dimos-sim";
          runtimeInputs = aggregation.getAll { attrPath = [ "simTool" ]; };
          text = (''
          # a writable project root (dimos looks for .git) whose dimos/ links into the store
          root="''${DIMOS_SIM_ROOT:-''${XDG_CACHE_HOME:-$HOME/.cache}/dimos-sim-root}"
          mkdir -p "$root/.git"
          ln -sfn ${env}/${python.sitePackages}/dimos "$root/dimos"
          export PYTHONPATH="$root''${PYTHONPATH:+:$PYTHONPATH}"
          export DIMOS_DATA_DIR=${data}
          # pydantic's plugin lookup reads every package's entry points, downloading all of them on trynix
          export PYDANTIC_DISABLE_PLUGINS="''${PYDANTIC_DISABLE_PLUGINS:-__all__}"
        '' + pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
          # mujoco viewer: nixpkgs' glfw, and libglvnd to load the GPU driver from /run/opengl-driver; nix's mesa last, for hosts without one (non-NixOS)
          export PYGLFW_LIBRARY="''${PYGLFW_LIBRARY:-${pkgs.glfw}/lib/libglfw.so}"
          export LD_LIBRARY_PATH="${pkgs.libglvnd}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}:${pkgs.mesa}/lib"
        '' + ''
          if [ $# -eq 0 ] || [ "''${1#-}" != "$1" ]; then
            echo "usage: dimos-sim <blueprint> [dimos run flags]" >&2
            exit 2
          fi
          exec ${env}/bin/dimos run "$@"
        '');
        };

        # ------------------------------------------------------------
        # 1. Shared package list (tool-chain + project deps)
        # ------------------------------------------------------------
        # we "flag" each package with what we need it for (e.g. LD_LIBRARY_PATH, nativeBuildInputs vs buildInputs, etc)
        aggregation = lib.aggregator [
          ### Core shell & utils
          { vals.pkg=pkgs.bashInteractive;    flags={}; }
          { vals.pkg=pkgs.coreutils;          flags={}; }
          { vals.pkg=pkgs.gh;                 flags={}; }
          { vals.pkg=pkgs.stdenv.cc.cc.lib;   flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.stdenv.cc;          flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.gfortran.cc.lib;    flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.cctools;            flags={}; onlyIf=pkgs.stdenv.hostPlatform.isDarwin; } # for pip install opencv-python
          { vals.pkg=pkgs.pcre2;              flags={ ldLibraryGroup=pkgs.stdenv.hostPlatform.isDarwin; packageConfGroup=pkgs.stdenv.hostPlatform.isDarwin; }; }
          { vals.pkg=pkgs.libsysprof-capture; flags.packageConfGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isDarwin; }
          { vals.pkg=pkgs.xcbuild;            flags={}; onlyIf=pkgs.stdenv.hostPlatform.isDarwin; }
          { vals.pkg=pkgs.git-lfs;            flags={}; }
          { vals.pkg=pkgs.gnugrep;            flags={}; }
          { vals.pkg=pkgs.gnused;             flags={}; }
          { vals.pkg=pkgs.iproute2;           flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.pkg-config;         flags={}; }
          { vals.pkg=pkgs.git;                flags={}; }
          { vals.pkg=pkgs.opensshWithKerberos;flags={}; }
          { vals.pkg=pkgs.unixtools.ifconfig; flags={}; }
          { vals.pkg=pkgs.unixtools.netstat;  flags={}; }


          ### Python + static analysis
          # python comes from devEnvs (built from uv.lock); uv is only for editing the lock
          { vals.pkg=pkgs.uv;                           flags={}; }
          { vals.pkg=pkgs.pre-commit;                   flags={}; }

          { vals.pkg=pkgs.cargo;                        flags={}; }
          { vals.pkg=pkgs.rustc;                        flags={}; }

          ### Runtime deps
          { vals.pkg=pkgs.portaudio;                 flags={ldLibraryGroup=true; packageConfGroup=true;}; }

          ### Graphics / X11 stack
          { vals.pkg=pkgs.libGL;              flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libGLU;             flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.mesa;               flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.glfw;               flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libx11;             flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxi;              flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxext;            flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxrandr;          flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxinerama;        flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxcursor;         flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxfixes;          flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxrender;         flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxdamage;         flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxcomposite;      flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxcb;             flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxscrnsaver;      flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.libxxf86vm;         flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.udev;               flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.SDL2;               flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.SDL2.dev;           flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.zlib;               flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### GTK / OpenCV helpers
          { vals.pkg=pkgs.glib;                  flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.gtk3;                  flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.gdk-pixbuf;            flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.gobject-introspection; flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### GStreamer
          { vals.pkg=pkgs.gst_all_1.gstreamer;          flags.ldLibraryGroup=true; flags.giTypelibGroup=true; }
          { vals.pkg=pkgs.gst_all_1.gst-plugins-base;   flags.ldLibraryGroup=true; flags.giTypelibGroup=true; }
          { vals.pkg=pkgs.gst_all_1.gst-plugins-good;   flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.gst_all_1.gst-plugins-bad;    flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.gst_all_1.gst-plugins-ugly;   flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.pkg=pkgs.python314Packages.gst-python; flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### Open3D & build-time
          { vals.pkg=pkgs.eigen;         flags={}; }
          { vals.pkg=pkgs.cmake;         flags={}; }
          { vals.pkg=pkgs.ninja;         flags={}; }
          { vals.pkg=pkgs.jsoncpp;       flags={}; }
          { vals.pkg=pkgs.libjpeg;       flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.libjpeg_turbo; flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.libpng;        flags={}; }
          { vals.pkg=pkgs.libidn2;       flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.libusb1;       flags.ldLibraryGroup=true; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### Docs generators
          { vals.pkg=pkgs.pikchr;        flags={}; }
          { vals.pkg=pkgs.graphviz;      flags={}; }
          { vals.pkg=pkgs.imagemagick;   flags={}; }
          { vals.pkg=diagon.legacyPackages.${system}.diagon;   flags={}; }

          ### LCM (Lightweight Communications and Marshalling)
          # the python `lcm` module comes from uv.lock like every other python package
          { vals.pkg=lcm-extended.packages.${system}.lcm; flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.cyclonedds; flags.ldLibraryGroup=true; flags.packageConfGroup=true; }

          ### Python packages: what uv.lock doesn't record (forPython: the packages it's for)
          # the aarch64 wheel links libgfortran and libidn2
          { vals.forPython=[ "open3d" ];                vals.pythonLib=[ pkgs.gfortran.cc.lib pkgs.libidn2 ]; onlyIf=pkgs.stdenv.hostPlatform.isLinux && pkgs.stdenv.hostPlatform.isAarch64; }
          # the x86_64 wheel links libidn2 and libusb-1.0
          { vals.forPython=[ "open3d" ];                vals.pythonLib=[ pkgs.libidn2 pkgs.libusb1 ]; onlyIf=pkgs.stdenv.hostPlatform.isLinux && pkgs.stdenv.hostPlatform.isx86_64; }
          # the x86_64 wheel ships an optional TBB threading layer
          { vals.forPython=[ "numba" ];                 vals.pythonLib=pkgs.tbb;         onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.forPython=[ "open3d" ];                vals.pythonLib=pkgs.systemdLibs; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.forPython=[ "nvidia-cufile-cu12" ];    vals.pythonLib=pkgs.rdma-core;   onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          # its MPI, PMIx, UCX and libfabric plugins are optional (multi-node) and loaded on demand
          { vals.forPython=[ "nvidia-nvshmem-cu12" ];   vals.pythonLib=pkgs.rdma-core;   onlyIf=pkgs.stdenv.hostPlatform.isLinux;
            vals.ignoreMissingLibs=[ "libmpi.so.40" "libpmix.so.2" "liboshmem.so.40" "libucs.so.0" "libucp.so.0" "libfabric.so.1" ]; }
          # its sdist compiles against it
          { vals.forPython=[ "pyaudio" ];               vals.pythonLib=pkgs.portaudio; }
          # optional parts that link libraries from elsewhere: the machine's CUDA driver, open3d's torch ops
          { vals.forPython=[ "torch" ];  vals.ignoreMissingLibs=[ "libcuda.so.1" ]; }
          { vals.forPython=[ "open3d" ]; vals.ignoreMissingLibs=[ "libtorch.so" "libtorch_cpu.so" "libtorch_cuda.so" "libc10.so" "libc10_cuda.so" "libcudart.so.12" ]; }
          # its py3-none-any wheel lacks the native library, so take this platform's wheel from the lock
          { vals.forPython=[ "wasmtime" ]; vals.platformWheel=true; }
          # its build hook otherwise expects web assets that a deno build makes outside nix
          { vals.forPython=[ "dimos-web" ]; vals.buildEnv.DIMOS_ALLOW_MISSING_COCKPIT="1"; }
          # MuJoCo 4 splits these extensions from libmujoco, which sits directly in the core wheel's mujoco/ folder.
          {
            vals.forPython=[ "mujoco-studio" "mujoco-usd" ];
            onlyIf=pkgs.stdenv.hostPlatform.isLinux;
            vals.postInstall=''
              addAutoPatchelfSearchPath ${py.pythonSet.mujoco-core}/${py.python.sitePackages}/mujoco
            '';
          }
          # libraries loaded by name (ctypes), which nix can't see
          {
            vals.forPython=[ "soundfile" ];
            onlyIf=pkgs.stdenv.hostPlatform.isLinux;
            vals.postInstall=''
              substituteInPlace $out/${py.python.sitePackages}/soundfile.py --replace-fail \
                "_explicit_libname = 'libsndfile.so'" \
                "_explicit_libname = '${pkgs.libsndfile.out}/lib/libsndfile.so'"
            '';
          }
          {
            vals.forPython=[ "sounddevice" ];
            onlyIf=pkgs.stdenv.hostPlatform.isLinux;
            vals.postInstall=''
              substituteInPlace $out/${py.python.sitePackages}/sounddevice.py --replace-fail \
                "from ctypes.util import find_library as _find_library" \
                "from ctypes.util import find_library as _ctypes_find_library
              _find_library = lambda name: '${pkgs.portaudio}/lib/libportaudio${pkgs.stdenv.hostPlatform.extensions.sharedLibrary}' if name == 'portaudio' else _ctypes_find_library(name)"
            '';
          }
          # its include/ copy keeps the store's read-only modes, so a later rmtree fails
          {
            vals.forPython=[ "dimos-cdrgen" ];
            vals.postInstall=''
              substituteInPlace $out/${py.python.sitePackages}/dimos_cdrgen/cpp.py --replace-fail \
                'shutil.copytree(Path(__file__).parent / "include", output / "include", dirs_exist_ok=True)' \
                'shutil.copytree(Path(__file__).parent / "include", output / "include", dirs_exist_ok=True, copy_function=shutil.copyfile); [p.chmod(p.stat().st_mode | 0o200) for p in [output / "include", *(output / "include").rglob("*")]]'
            '';
          }

          ### On the sim app's PATH: git for GitPython at import; prlimit, sysctl and ip for dimos's system configurators
          { vals.simTool=pkgs.coreutils; }
          { vals.simTool=pkgs.gitMinimal; }
          { vals.simTool=pkgs.util-linux; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.simTool=pkgs.procps;     onlyIf=pkgs.stdenv.hostPlatform.isLinux; }
          { vals.simTool=pkgs.iproute2;   onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### On the tests app's PATH, since some tests shell out to them (cc for uv-made envs that build dimos from source)
          { vals.testTool=pkgs.uv; }
          { vals.testTool=pkgs.procps; }
          { vals.testTool=pkgs.git; }
          { vals.testTool=pkgs.git-lfs; }
          { vals.testTool=pkgs.deno; }
          { vals.testTool=pkgs.stdenv.cc; }
        ];

        # ------------------------------------------------------------
        # 2. group / aggregate our packages
        # ------------------------------------------------------------
        devPackages = aggregation.getAll { attrPath=[ "pkg" ]; };
        ldLibraryPackages = aggregation.getAll { hasAllFlags=[ "ldLibraryGroup" ]; attrPath=[ "pkg" ]; };
        giTypelibPackagesString = aggregation.getAll {
          hasAllFlags=[ "giTypelibGroup" ];
          attrPath=[ "pkg" ];
          strAppend="/lib/girepository-1.0";
          strJoin=":";
        };
        packageConfPackagesString = (aggregation.getAll {
            hasAllFlags=[ "packageConfGroup" ];
            attrPath=[ "pkg" ];
            strAppend="/lib/pkgconfig";
            strJoin=":";
        });

        # ------------------------------------------------------------
        # 3. Host interactive shell  →  `nix develop`
        # ------------------------------------------------------------
        # the env-specific part of every dev shell
        pythonHook = env: ''
          PROJECT_ROOT=$(git rev-parse --show-toplevel 2>/dev/null || echo "$PWD")
          unset PYTHONPATH
          export UV_PYTHON="${py.python}/bin/python"
          export UV_PYTHON_DOWNLOADS=never
          # nix's glibc can't find the system's zoneinfo, so a named TZ would fall back to UTC
          export TZDIR="''${TZDIR:-${pkgs.tzdata}/share/zoneinfo}"
        '' + pkgs.lib.optionalString (!isCheckout && pkgs.stdenv.hostPlatform.isLinux) ''
          # uv installs nixpkgs' pyaudio wheel instead of building the sdist, whose setup.py puts the host's /usr/include before nix's glibc headers
          export UV_FIND_LINKS="${py.python.pkgs.pyaudio.dist}"
        '' + pkgs.lib.optionalString isCheckout ''
          # the editable env imports dimos from this checkout
          export DIMOS_REPO_ROOT="$PROJECT_ROOT"
          # uv may edit uv.lock, but never builds or syncs an env of its own
          export UV_NO_SYNC=1
          # `uv run` uses the nix env instead of making an empty .venv
          export UV_PROJECT_ENVIRONMENT="${env}"
          # dimos.msgs.raw is generated from packages/dimos-core/msgs, which the build hook does only when uv builds dimos-core
          ${py.python}/bin/python "$PROJECT_ROOT/packages/dimos-core/python/dimos/messages/generate_python.py" "$PROJECT_ROOT/packages/dimos-core/python/dimos/msgs/raw" "$PROJECT_ROOT/packages/dimos-core/msgs" || echo "warning: could not generate dimos/msgs/raw" >&2
        '';
        shellHook = env: (pythonHook env) + ''
          shopt -s nullglob 2>/dev/null || setopt +o nomatch 2>/dev/null || true # allow globs to be empty without throwing an error
          if [ "$OSTYPE" = "linux-gnu" ]; then
            # Create nvidia-only lib symlinks to avoid glibc conflicts
            NVIDIA_LIBS_DIR="/tmp/nix-nvidia-libs"
            mkdir -p "$NVIDIA_LIBS_DIR"
            for lib in /usr/lib/libcuda.so* /usr/lib/libnvidia*.so* /usr/lib/x86_64-linux-gnu/libnvidia*.so*; do
              [ -e "$lib" ] && ln -sf "$lib" "$NVIDIA_LIBS_DIR/" 2>/dev/null
            done
          fi
          export LD_LIBRARY_PATH="$NVIDIA_LIBS_DIR:${pkgs.lib.makeLibraryPath ldLibraryPackages}:$LD_LIBRARY_PATH"
          export DISPLAY=:0
          export GI_TYPELIB_PATH="${giTypelibPackagesString}:$GI_TYPELIB_PATH"
          export PKG_CONFIG_PATH=${lib.escapeShellArg packageConfPackagesString}
          export CYCLONEDDS_HOME="${pkgs.cyclonedds}"
          export CMAKE_PREFIX_PATH="${pkgs.cyclonedds}:$CMAKE_PREFIX_PATH"

          [ -f "$PROJECT_ROOT/motd" ] && cat "$PROJECT_ROOT/motd"
          # Resolve the real hooks dir (shared across worktrees, where .git is a
          # file pointing elsewhere) so we don't re-run `pre-commit install` and
          # trip its "refusing with core.hooksPath set" error.
          HOOKS_DIR=$(git -C "$PROJECT_ROOT" rev-parse --git-path hooks 2>/dev/null)
          [ -f "$PROJECT_ROOT/.pre-commit-config.yaml" ] && [ -n "$HOOKS_DIR" ] && [ ! -f "$HOOKS_DIR/pre-commit" ] && pre-commit install --install-hooks
        '';
        # a dimos source checkout, which has the packages, not a library project that only downloaded this flake
        isCheckout = builtins.pathExists ./packages/dimos-core/python/pyproject.toml;
        devShell = env: pkgs.mkShell {
          # first, so its python wins over any a tool brings along
          buildInputs = [ env ] ++ devPackages;
          shellHook = shellHook env;
        };
        devShells = {
          # basic shell (blends with your current environment)
          # a library project (no dimos packages next to this flake, even with a uv.lock of its own) gets plain python, and uv makes its .venv
          default = devShell (if isCheckout then devEnvs.default else py.python);
          # dimos-core alone, and nothing else but uv and git
          core = pkgs.mkShell {
            buildInputs = [ devEnvs.core pkgs.uv pkgs.git ];
            shellHook = pythonHook devEnvs.core;
          };
          sim = devShell devEnvs.sim;
          go2 = devShell devEnvs.go2;
          # strict shell (creates a fake home, only select exteral commands (e.g. sudo) from your system are available)
          isolated = (xome.simpleMakeHomeFor {
            inherit pkgs;
            pure = true;
            commandPassthrough = [ "sudo" "nvim" "code" "sysctl" "sw_vers" "git" "vim" "emacs" "openssl" "ssh" "osascript" "otool" "hidutil" "logger" "codesign" ]; # e.g. use external nvim instead of nix's
            # commonly needed for MacOS: [ "osascript" "otool" "hidutil" "logger" "codesign" ]
            homeSubpathPassthrough = [ "cache/nix/" ]; # share nix cache between projects
            homeModule = {
              # for home-manager examples, see:
              # https://deepwiki.com/nix-community/home-manager/5-configuration-examples
              # all home-manager options:
              # https://nix-community.github.io/home-manager/options.xhtml
              home.homeDirectory = "/tmp/virtual_homes/dimos";
              home.stateVersion = "25.11";
              home.packages = devPackages ++ [ devEnvs.default ];

              programs = {
                home-manager = {
                  enable = true;
                };
                zsh = {
                  enable = true;
                  enableCompletion = true;
                  autosuggestion.enable = true;
                  syntaxHighlighting.enable = true;
                  shellAliases.ll = "ls -la";
                  history.size = 100000;
                  # this is kinda like .zshrc
                  initContent = ''
                    # most people expect comments in their shell to to work
                    setopt interactivecomments
                    # fix emoji prompt offset issues (this shouldn't lock people into English b/c LANG can be non-english)
                    export LC_CTYPE=en_US.UTF-8
                    ${shellHook devEnvs.default}
                  '';
                };
                starship = {
                  enable = true;
                  enableZshIntegration = true;
                  settings = {
                    character = {
                      success_symbol = "[▣](bold green)";
                      error_symbol = "[▣](bold red)";
                    };
                  };
                };
              };
            };
          }).default;
        };

        # ------------------------------------------------------------
        # 4. Closure copied into the OCI image rootfs
        # ------------------------------------------------------------
        imageRoot = pkgs.buildEnv {
          name = "dimos-image-root";
          paths = devPackages ++ [ devEnvs.default ];
          pathsToLink = [ "/bin" ];
        };

      in {
        ## Local dev shell
        devShells = devShells;

        ## the packages without the models and the viewer, and their python deps, all from nix (`nix run .#dimos -- run <blueprint>`)
        packages.dimos = py.env;
        ## pytest against this checkout (run from its root): `nix run .#tests -- -n auto`
        apps.tests = {
          type = "app";
          program = "${pkgs.writeShellApplication {
            name = "dimos-tests";
            runtimeInputs = [ devEnvs.default ] ++ aggregation.getAll { attrPath = [ "testTool" ]; };
            # some tests set TZ to a named zone
            text = ''
              export TZDIR="''${TZDIR:-${pkgs.tzdata}/share/zoneinfo}"
              export DIMOS_REPO_ROOT="''${DIMOS_REPO_ROOT:-$(git rev-parse --show-toplevel)}"
              # uv-made envs (isolated_python) use nix's python; a downloaded one can't run here
              export UV_PYTHON="${py.python}/bin/python"
              export UV_PYTHON_DOWNLOADS=never
            '' + lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
              # the system libraries pip wheels (numpy, opencv, ...) expect, same set as the dev shell
              export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath ldLibraryPackages}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
            '' + ''
              exec pytest "$@"
            '';
          }}/bin/dimos-tests";
        };
        ## a sim blueprint (`nix run .#sim -- go2-sim --viewer none`)
        packages.sim = simApp { env = py.go2Env; archives = { go2_sim = "f4a154d8be7ba9855c8292fde5e051dda591a35d58a1d74b63484b8ef679575c"; }; };
        ## the go2 sim with the `.#go2` shell's packages (no rerun): `SIMULATION=mujoco nix run .#go2 -- unitree-go2`
        packages.go2 = simApp {
          env = py.go2Env;
          archives = {
            mujoco_sim = "4232d61e4af19dee0c0e3a8f55f2c1b48b28a70f810ff17039876a48b999d6d2";
            mujoco_menagerie = "5d19265c8aefb6e80b92b803ae164f18d214b827f9f090436eccdf831c5db236";
            mujoco_office_555 = "557f52ae7d224fc250f42957035a60a3921ad1c4ea22ed2e714bc49e21ba30af";
          };
        };
        apps.go2 = { type = "app"; program = "${self.packages.${system}.go2}/bin/dimos-sim"; };
        apps.sim = { type = "app"; program = "${self.packages.${system}.sim}/bin/dimos-sim"; };
        ## `nix run . -- <blueprint>`
        packages.default = self.packages.${system}.sim;
        apps.default = self.apps.${system}.sim;

        ## Layered docker image with DockerTools
        packages.devcontainer = pkgs.dockerTools.buildLayeredImage {
          name      = "dimensional/dimos-dev";
          tag       = "latest";
          contents  = [ imageRoot ];
          config = {
            WorkingDir = "/workspace";
            Cmd        = [ "bash" ];
          };
        };
      });
}
