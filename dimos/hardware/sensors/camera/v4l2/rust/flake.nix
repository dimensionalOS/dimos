{
  description = "V4L2 camera native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
  };

  # packages.default: software JPEG. packages.jetson (aarch64-linux): the hardware JPEG path, built against NVIDIA's
  # multimedia packages. The thor build uses the JetPack 7 JPEG ABI.
  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix }:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-v4l2-camera";

        src = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "result-jetson" "result-thor" "__pycache__" ]; };
        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; };

        nvidiaDeb = version: repo: pname: hash: pkgs.fetchurl {
          url = "https://repo.download.nvidia.com/jetson/${repo}/pool/main/n/${pname}/${pname}_${version}_arm64.deb";
          inherit hash;
        };
        # Headers and the two libraries capture.c links; libnvjpeg itself is dlopen'd from the Jetson at runtime.
        multimedia = version: repo: apiHash: utilsHash: multimediaHash:
          pkgs.runCommand "jetson-multimedia-${version}" { nativeBuildInputs = [ pkgs.dpkg ]; } ''
            for deb in ${nvidiaDeb version "common" "nvidia-l4t-jetson-multimedia-api" apiHash} \
                       ${nvidiaDeb version repo "nvidia-l4t-multimedia-utils" utilsHash} \
                       ${nvidiaDeb version repo "nvidia-l4t-multimedia" multimediaHash}; do
              dpkg-deb -x $deb $out
            done
          '';
        jetpack6 = multimedia "36.4.7-20250918154033" "t234"
          "sha256-/z5jNgbhBVuE2fHlSdXBjsEoXqJhWxPA1bQK414Eu6g="
          "sha256-HxTO82T4vzDa9LxIH8K3UhUsuZYZlX8nZAARKUbVelk="
          "sha256-Kt19t3cmVWRMZIIgH5hR2kC00emINZVGolb0mb0r89Y=";
        jetpack7 = multimedia "39.2.1-20260806224157" "som"
          "sha256-/ojb6K/kFY9ZheMv0N3cg3aAkXiLO9H/vI2HhJLO4ws="
          "sha256-cbrXWNEqSGrFX1xcwSsfkIuIERt2lYN647dsaC6XIi0="
          "sha256-XwcPKACP9ZqflI3YsLf2zIZChaWVhkBD62gu/OkT98o=";

        ours = [ name "dimos-module" "dimos-module-macros" ];
        callWith = sdk: mode: import generated {
          inherit pkgs;
          buildRustCrateForPkgs = cratePkgs: crate:
            (cratePkgs.buildRustCrate.override {
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                # Builds libjpeg-turbo from source (the `cmake` feature).
                turbojpeg-sys = attrs: { nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.cmake pkgs.nasm ]; };
                ${name} = attrs: pkgs.lib.optionalAttrs (sdk != null) {
                  preConfigure = ''
                    export JETSON_MULTIMEDIA_API=${sdk}/usr/src/jetson_multimedia_api/include
                    export JETSON_LIBS=${sdk}/usr/lib/aarch64-linux-gnu/nvidia
                  '';
                  # Those libraries reference the rest of the driver, which only the Jetson has.
                  extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-Wl,--allow-shlib-undefined" ];
                };
              };
            }) (crate // pkgs.lib.optionalAttrs (mode != null && builtins.elem crate.crateName ours) ({
              release = false;
              extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-C" "debuginfo=0" ];
            } // pkgs.lib.optionalAttrs (mode == "lint") {
              useClippy = true;
              capLints = "forbid";
              extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-D" "warnings" "-C" "debuginfo=0" ];
            }));
        };
        buildOf = called:
          if called ? rootCrate then called.rootCrate.build
          else called.workspaceMembers.${name}.build;

        # nix's glibc doesn't read ld.so.cache, so point it at JetPack's driver directories; nvbufsurface's libEGL and libstdc++ come from nix.
        withJetPack = unwrapped: let
          launcher = pkgs.writeShellScript "v4l2_camera" ''
            export LD_LIBRARY_PATH=${pkgs.libglvnd}/lib:${pkgs.stdenv.cc.cc.lib}/lib:/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu/tegra:/opt/nvidia/l4t-gpu-libs/openrm:/usr/lib/aarch64-linux-gnu/tegra-egl''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
            [ -e /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && export __EGL_VENDOR_LIBRARY_FILENAMES=''${__EGL_VENDOR_LIBRARY_FILENAMES:-/usr/share/glvnd/egl_vendor.d/10_nvidia.json}
            exec ${unwrapped}/bin/v4l2_camera "$@"
          '';
        in pkgs.runCommand "v4l2-camera-jetson" { } ''
          mkdir -p $out/bin $out/libexec
          ln -s ${launcher} $out/bin/v4l2_camera
          ln -s ${unwrapped}/bin/v4l2_camera $out/libexec/v4l2_camera
        '';
      in {
        packages = {
          default = buildOf (callWith null null);
          lint = (buildOf (callWith null "lint")).override { runTests = true; testCrateFlags = [ "--list" ]; };
          tests = (buildOf (callWith null "test")).override { runTests = true; };
        } // pkgs.lib.optionalAttrs (system == "aarch64-linux") {
          jetson = withJetPack (buildOf (callWith jetpack6 null));
          thor = withJetPack (buildOf (callWith jetpack7 null));
        };
        checks.lint = self.packages.${system}.lint;
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell { packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ]; };
      });
}
