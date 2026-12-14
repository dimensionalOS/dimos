{
  description = "Fiducial detector native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-builtin_interfaces-Time = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/builtin_interfaces/Time.lcm"; flake = false; };
    lcm-foxglove_msgs-CompressedVideo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/foxglove_msgs/CompressedVideo.lcm"; flake = false; };
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Quaternion = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/geometry_msgs/Quaternion.lcm"; flake = false; };
    lcm-geometry_msgs-Vector3 = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/geometry_msgs/Vector3.lcm"; flake = false; };
    lcm-sensor_msgs-CameraInfo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/sensor_msgs/CameraInfo.lcm"; flake = false; };
    lcm-sensor_msgs-Image = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/sensor_msgs/Image.lcm"; flake = false; };
    lcm-sensor_msgs-RegionOfInterest = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/sensor_msgs/RegionOfInterest.lcm"; flake = false; };
    lcm-std_msgs-Header = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/std_msgs/Header.lcm"; flake = false; };
    lcm-std_msgs-Time = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/std_msgs/Time.lcm"; flake = false; };
    lcm-vision_msgs-BoundingBox3D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/vision_msgs/BoundingBox3D.lcm"; flake = false; };
    lcm-vision_msgs-Detection3D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/vision_msgs/Detection3D.lcm"; flake = false; };
    lcm-vision_msgs-Detection3DArray = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/vision_msgs/Detection3DArray.lcm"; flake = false; };
    lcm-vision_msgs-ObjectHypothesis = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/vision_msgs/ObjectHypothesis.lcm"; flake = false; };
    lcm-vision_msgs-ObjectHypothesisWithPose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/913ba6b26661bac049030610977553b8e5171927/packages/dimos-core/msgs/vision_msgs/ObjectHypothesisWithPose.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-fiducial-detector";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        here = "dimos/perception/fiducial/rust";
        # The crate and the .lcm files at their repo-relative places, so messages!' dir resolves.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here}
          cp -r ${own}/. $out/${here} && chmod -R u+w $out
          ${addMessages "$out/packages/dimos-core/msgs" inputs}
        '';
        # messages!' dir points outside the crate's folder, so it builds from the whole src.
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (crate.crateName == name) { inherit src; workspace_member = here; };
        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; cargoToml = "${here}/Cargo.toml"; };

        ours = [ name "dimos-module" "dimos-module-macros" ];
        callWith = mode: import generated {
          inherit pkgs;
          buildRustCrateForPkgs = cratePkgs: crate:
            # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
            (cratePkgs.buildRustCrate.override {
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                # buildRustCrate names its build-script metadata DEP_FFMPEG_SYS_NEXT_*, ffmpeg-next reads
                # DEP_FFMPEG_* (the crate's links = "ffmpeg"), so the FFmpeg version reaches it under that name.
                ffmpeg-sys-next = _: {
                  nativeBuildInputs = [ pkgs.pkg-config pkgs.rustPlatform.bindgenHook ];
                  buildInputs = [ pkgs.ffmpeg-headless ];
                  postConfigure = ''
                    sed -i -e '/DEP_FFMPEG_SYS_NEXT_[0-9]/d' -e 's/DEP_FFMPEG_SYS_NEXT_/DEP_FFMPEG_/' target/env
                  '';
                };
              };
            }) (crate // fromWholeSrc crate // pkgs.lib.optionalAttrs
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
        buildOf = called:
          if called ? rootCrate then called.rootCrate.build
          else called.workspaceMembers.${name}.build;

        rustTools = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ];
      in {
        packages.default = buildOf (callWith null);
        packages.${name} = self.packages.${system}.default;

        packages.lint = (buildOf (callWith "lint")).override {
          runTests = true;
          testCrateFlags = [ "--list" ];
        };
        checks.lint = self.packages.${system}.lint;

        packages.tests = (buildOf (callWith "test")).override { runTests = true; };
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell { packages = rustTools; };
      });
}
