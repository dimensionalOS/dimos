{
  description = "V4L2 camera native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-sensor_msgs-CompressedImage = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/fc20ce86f16175ae7698889e5238335b0e352be4/packages/dimos-core/msgs/sensor_msgs/CompressedImage.lcm"; flake = false; };
  };

  # packages.default: software JPEG. packages.l4t-r36 and packages.l4t-r39 (aarch64-linux): the hardware JPEG path,
  # built against NVIDIA's multimedia packages of that L4T release (JetPack 6 and JetPack 7.2). The JPEG ABI changed
  # in r38 and again in r39, on Orin and Thor alike, so a build only encodes on the release it names.
  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-v4l2-camera";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "result-l4t-r36" "result-l4t-r39" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        here = "dimos/hardware/sensors/camera/v4l2/rust";
        # The crate and the .lcm files at their repo-relative places, so messages!' dir resolves.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here}
          cp -r ${own}/. $out/${here} && chmod -R u+w $out
          ${addMessages "$out/packages/dimos-core/msgs" inputs}
        '';
        # messages!' dir points outside the crate's folder, so it builds from the whole src.
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (crate.crateName == name) { inherit src; workspace_member = here; };
        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; cargoToml = "${here}/Cargo.toml"; };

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
        r36 = multimedia "36.4.7-20250918154033" "t234"
          "sha256-/z5jNgbhBVuE2fHlSdXBjsEoXqJhWxPA1bQK414Eu6g="
          "sha256-HxTO82T4vzDa9LxIH8K3UhUsuZYZlX8nZAARKUbVelk="
          "sha256-Kt19t3cmVWRMZIIgH5hR2kC00emINZVGolb0mb0r89Y=";
        r39 = multimedia "39.2.1-20260806224157" "som"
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
            }) (crate // fromWholeSrc crate // pkgs.lib.optionalAttrs (mode != null && builtins.elem crate.crateName ours) ({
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
            # L4T r39 keeps libcuda in one folder per GPU driver (nvgpu on Orin, openrm on Thor) and names the active one here.
            gpu_libs=$(cat /etc/ld.so.conf.d/000-nvidia-gpu-libs.conf 2>/dev/null)
            export LD_LIBRARY_PATH=${pkgs.libglvnd}/lib:${pkgs.stdenv.cc.cc.lib}/lib:/usr/lib/aarch64-linux-gnu/nvidia:/usr/lib/aarch64-linux-gnu/tegra''${gpu_libs:+:$gpu_libs}:/usr/lib/aarch64-linux-gnu/tegra-egl''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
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
          l4t-r36 = withJetPack (buildOf (callWith r36 null));
          l4t-r39 = withJetPack (buildOf (callWith r39 null));
        };
        checks.lint = self.packages.${system}.lint;
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell { packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ]; };
      });
}
