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
        py = import ./nix/python.nix {
          inherit pkgs uv2nix pyproject-nix pyproject-build-systems;
          lib = pkgs.lib;
          workspaceRoot = ./.;
        };
        # python envs for the dev shells: `nix develop` gets `all` (on CPU) + sim + tests
        devEnvs = {
          default = py.devEnv "dev" { dimos = [ "apriltag" "drone" "manipulation" "misc" "scene" "unitree" "webrtc" "cpu" "sim" "tests" ]; };
          core = py.devEnv "core" { dimos = [ ]; };
          sim = py.devEnv "sim" { dimos = [ "sim" "cpu" ]; };
          # the `unitree` extra minus its `base` (agents, perception, rerun), small enough for the browser
          go2 = py.devEnv "go2" { dimos = [ "sim" "cpu" "mapping" ]; unitree-webrtc-connect = [ ]; };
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
          { vals.pkg=pkgs.python312Packages.gst-python; flags={}; onlyIf=pkgs.stdenv.hostPlatform.isLinux; }

          ### Open3D & build-time
          { vals.pkg=pkgs.eigen;         flags={}; }
          { vals.pkg=pkgs.cmake;         flags={}; }
          { vals.pkg=pkgs.ninja;         flags={}; }
          { vals.pkg=pkgs.jsoncpp;       flags={}; }
          { vals.pkg=pkgs.libjpeg;       flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.libjpeg_turbo; flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.libpng;        flags={}; }
          { vals.pkg=pkgs.libidn2;       flags.ldLibraryGroup=true; }

          ### Docs generators
          { vals.pkg=pkgs.pikchr;        flags={}; }
          { vals.pkg=pkgs.graphviz;      flags={}; }
          { vals.pkg=pkgs.imagemagick;   flags={}; }
          { vals.pkg=diagon.legacyPackages.${system}.diagon;   flags={}; }

          ### LCM (Lightweight Communications and Marshalling)
          # the python `lcm` module comes from uv.lock like every other python package
          { vals.pkg=lcm-extended.packages.${system}.lcm; flags.ldLibraryGroup=true; }
          { vals.pkg=pkgs.cyclonedds; flags.ldLibraryGroup=true; flags.packageConfGroup=true; }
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
          # the editable env imports dimos from this checkout
          export DIMOS_REPO_ROOT="$PROJECT_ROOT"
          unset PYTHONPATH
          # uv may edit uv.lock, but never builds or syncs an env of its own
          export UV_NO_SYNC=1
          export UV_PYTHON="${py.python}/bin/python"
          export UV_PYTHON_DOWNLOADS=never
          # `uv run` uses the nix env instead of making an empty .venv
          export UV_PROJECT_ENVIRONMENT="${env}"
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
        devShell = env: pkgs.mkShell {
          # first, so its python wins over any a tool brings along
          buildInputs = [ env ] ++ devPackages;
          shellHook = shellHook env;
        };
        devShells = {
          # basic shell (blends with your current environment)
          default = devShell devEnvs.default;
          # dimos with no extras, and nothing else but uv and git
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

        ## dimos and its python deps, all from nix (`nix run .#dimos -- run <blueprint>`)
        packages.dimos = py.env;
        ## pytest against this checkout (run from its root): `nix run .#tests -- -n auto`
        apps.tests = {
          type = "app";
          # some tests shell out to these
          program = "${pkgs.writeShellApplication {
            name = "dimos-tests";
            # cc for the uv-made envs that build dimos from source
            runtimeInputs = [ devEnvs.default pkgs.uv pkgs.procps pkgs.git pkgs.git-lfs pkgs.deno pkgs.stdenv.cc ];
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
        packages.sim = pkgs.lib.makeOverridable (import ./nix/sim.nix) {
          inherit pkgs; env = py.env; python = py.python; src = ./.;
          # the data/.lfs archives in the store; for another sim, `.override { dataNames = [ ... ]; }`
          dataNames = [ "go2_sim" ];
        };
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
