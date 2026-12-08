{
  description = "The shared dimos crates: consumed as a git dependency, built here only to lint and test them";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages these crates and their tests name, and what they include: one pin per file.
    lcm-control_msgs-ControlValues = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/1e85f4214d5abaf0f5b331b5d80b88e72ad4dbba/dimos/messages/control_msgs/ControlValues.lcm"; flake = false; };
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/PoseStamped.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Quaternion = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Quaternion.lcm"; flake = false; };
    lcm-geometry_msgs-Transform = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Transform.lcm"; flake = false; };
    lcm-geometry_msgs-TransformStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/TransformStamped.lcm"; flake = false; };
    lcm-geometry_msgs-Twist = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Twist.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/TwistWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Vector3 = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/geometry_msgs/Vector3.lcm"; flake = false; };
    lcm-nav_msgs-Odometry = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/nav_msgs/Odometry.lcm"; flake = false; };
    lcm-sensor_msgs-CameraInfo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/CameraInfo.lcm"; flake = false; };
    lcm-sensor_msgs-Imu = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/Imu.lcm"; flake = false; };
    lcm-sensor_msgs-NavSatStatus = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/NavSatStatus.lcm"; flake = false; };
    lcm-sensor_msgs-PointCloud2 = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/PointCloud2.lcm"; flake = false; };
    lcm-sensor_msgs-PointField = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/PointField.lcm"; flake = false; };
    lcm-sensor_msgs-RegionOfInterest = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/sensor_msgs/RegionOfInterest.lcm"; flake = false; };
    lcm-std_msgs-Header = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/std_msgs/Header.lcm"; flake = false; };
    lcm-std_msgs-String = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/std_msgs/String.lcm"; flake = false; };
    lcm-std_msgs-Time = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/std_msgs/Time.lcm"; flake = false; };
    lcm-tf2_msgs-TFMessage = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/e11c6ac8074506da532dd5159964014dfbbf5c71/dimos/messages/tf2_msgs/TFMessage.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};

        own = nix-filter.lib { root = ./.; exclude = [ "target" "result" ]; };
        # messages! and dimos-module-macros/build.rs read dimos .lcm files from dimos/messages: put each lcm-<package>-<Type> input there, beside native/rust as in the repo.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/dimos/messages/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        src = pkgs.runCommand "dimos-native-rust-src" { } ''
          mkdir -p $out/native
          cp -r ${own} $out/native/rust && chmod -R u+w $out
          ${addMessages "$out" inputs}
        '';

        crateOf = name:
          let
            generated = crate2nix.tools.${system}.generatedCargoNix {
              inherit name src;
              cargoToml = "native/rust/${name}/Cargo.toml";
            };
            callWith = mode: import generated {
              inherit pkgs;
              buildRustCrateForPkgs = cratePkgs: crate:
                # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                (cratePkgs.buildRustCrate.override {
                  defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                    stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                    # Its build.rs reads ../../../dimos/messages, so it builds from src's root rather than its own folder.
                    dimos-module-macros = _: { inherit src; workspace_member = "native/rust/dimos-module-macros"; };
                    # Its tests' messages! find dimos/messages by walking up from the crate.
                    dimos-module = _: { inherit src; workspace_member = "native/rust/dimos-module"; };
                  };
                }) (crate // pkgs.lib.optionalAttrs
                  (mode != null && pkgs.lib.hasPrefix "dimos-module" crate.crateName)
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
          in {
            lint = (buildOf (callWith "lint")).override {
              runTests = true;
              testCrateFlags = [ "--list" ];
            };
            # The Linux build sandbox has no multicast-capable interface, so the LCM loopback tests only run under plain `cargo test`.
            tests = (buildOf (callWith "test")).override { runTests = true; testCrateFlags = [ "--skip" "lcm::multicast::loopback_tests" ]; };
          };

        module = crateOf "dimos-module";
        macros = crateOf "dimos-module-macros";
      in {
        packages.lint = pkgs.linkFarmFromDrvs "dimos-module-lint" [ module.lint macros.lint ];
        packages.tests = pkgs.linkFarmFromDrvs "dimos-module-tests" [ module.tests macros.tests ];
        checks.lint = self.packages.${system}.lint;
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShell {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ];
        };
      });
}
