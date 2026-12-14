{
  description = "Go2 DDS native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-builtin_interfaces-Time = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/builtin_interfaces/Time.lcm"; flake = false; };
    lcm-control_msgs-DynamicJointState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/control_msgs/DynamicJointState.lcm"; flake = false; };
    lcm-control_msgs-InterfaceValue = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/control_msgs/InterfaceValue.lcm"; flake = false; };
    lcm-foxglove_msgs-CompressedVideo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/foxglove_msgs/CompressedVideo.lcm"; flake = false; };
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Twist = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Twist.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/TwistWithCovariance.lcm"; flake = false; };
    lcm-nav_msgs-Odometry = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/nav_msgs/Odometry.lcm"; flake = false; };
    lcm-sensor_msgs-BatteryState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/BatteryState.lcm"; flake = false; };
    lcm-sensor_msgs-CameraInfo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/CameraInfo.lcm"; flake = false; };
    lcm-sensor_msgs-CompressedImage = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/CompressedImage.lcm"; flake = false; };
    lcm-sensor_msgs-Imu = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/Imu.lcm"; flake = false; };
    lcm-sensor_msgs-JointState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/JointState.lcm"; flake = false; };
    lcm-sensor_msgs-Joy = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/Joy.lcm"; flake = false; };
    lcm-sensor_msgs-RegionOfInterest = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/RegionOfInterest.lcm"; flake = false; };
    lcm-std_msgs-String = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/std_msgs/String.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-go2-dds";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        here = "dimos/robot/unitree/go2/dds/rust";
        # The crate and the .lcm files at their repo-relative places, so messages!' dir resolves.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here}
          cp -r ${own}/. $out/${here} && chmod -R u+w $out
          ${addMessages "$out/packages/dimos-core/msgs" inputs}
        '';
        # messages!' dir points outside the crate's folder, so it builds from the whole src.
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (crate.crateName == name) { inherit src; workspace_member = here; };
        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; cargoToml = "${here}/Cargo.toml"; };

        # The vendored cyclonedds-sys binds nixpkgs' cyclonedds (bindgen) instead of cloning and building its own.
        cyclonedds = attrs: {
          nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.rustPlatform.bindgenHook ];
          buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.cyclonedds ];
          preConfigure = ''
            export CYCLONEDDS_LIB_DIR=${pkgs.cyclonedds}/lib
            export CYCLONEDDS_INCLUDE_DIR=${pkgs.cyclonedds}/include
          '';
        };

        ours = [ name ];
        callWith = mode: import generated {
          inherit pkgs;
          buildRustCrateForPkgs = cratePkgs: crate:
            (cratePkgs.buildRustCrate.override {
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                cyclonedds-sys = cyclonedds;
                ${name} = cyclonedds;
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

        devShells.default = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt pkgs.cyclonedds pkgs.rustPlatform.bindgenHook ];
          CYCLONEDDS_LIB_DIR = "${pkgs.cyclonedds}/lib";
          CYCLONEDDS_INCLUDE_DIR = "${pkgs.cyclonedds}/include";
        };
      });
}
