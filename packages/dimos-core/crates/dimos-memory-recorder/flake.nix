{
  description = "Memory recorder native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-builtin_interfaces-Time = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/builtin_interfaces/Time.lcm"; flake = false; };
    lcm-foxglove_msgs-CompressedVideo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/foxglove_msgs/CompressedVideo.lcm"; flake = false; };
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-PointStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/PointStamped.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/PoseStamped.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovarianceStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/PoseWithCovarianceStamped.lcm"; flake = false; };
    lcm-geometry_msgs-Twist = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Twist.lcm"; flake = false; };
    lcm-geometry_msgs-TwistStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/TwistStamped.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/TwistWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovarianceStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/TwistWithCovarianceStamped.lcm"; flake = false; };
    lcm-geometry_msgs-Wrench = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/Wrench.lcm"; flake = false; };
    lcm-geometry_msgs-WrenchStamped = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/geometry_msgs/WrenchStamped.lcm"; flake = false; };
    lcm-nav_msgs-MapMetaData = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/nav_msgs/MapMetaData.lcm"; flake = false; };
    lcm-nav_msgs-OccupancyGrid = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/nav_msgs/OccupancyGrid.lcm"; flake = false; };
    lcm-nav_msgs-Odometry = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/nav_msgs/Odometry.lcm"; flake = false; };
    lcm-nav_msgs-Path = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/nav_msgs/Path.lcm"; flake = false; };
    lcm-sensor_msgs-CameraInfo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/CameraInfo.lcm"; flake = false; };
    lcm-sensor_msgs-CompressedImage = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/CompressedImage.lcm"; flake = false; };
    lcm-sensor_msgs-Image = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/Image.lcm"; flake = false; };
    lcm-sensor_msgs-Imu = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/Imu.lcm"; flake = false; };
    lcm-sensor_msgs-JointState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/JointState.lcm"; flake = false; };
    lcm-sensor_msgs-Joy = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/Joy.lcm"; flake = false; };
    lcm-sensor_msgs-RegionOfInterest = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/sensor_msgs/RegionOfInterest.lcm"; flake = false; };
    lcm-std_msgs-String = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/std_msgs/String.lcm"; flake = false; };
    lcm-vision_msgs-BoundingBox2D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/BoundingBox2D.lcm"; flake = false; };
    lcm-vision_msgs-BoundingBox3D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/BoundingBox3D.lcm"; flake = false; };
    lcm-vision_msgs-Detection2D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Detection2D.lcm"; flake = false; };
    lcm-vision_msgs-Detection2DArray = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Detection2DArray.lcm"; flake = false; };
    lcm-vision_msgs-Detection3D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Detection3D.lcm"; flake = false; };
    lcm-vision_msgs-Detection3DArray = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Detection3DArray.lcm"; flake = false; };
    lcm-vision_msgs-ObjectHypothesis = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/ObjectHypothesis.lcm"; flake = false; };
    lcm-vision_msgs-ObjectHypothesisWithPose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/ObjectHypothesisWithPose.lcm"; flake = false; };
    lcm-vision_msgs-Point2D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Point2D.lcm"; flake = false; };
    lcm-vision_msgs-Pose2D = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/packages/dimos-core/msgs/vision_msgs/Pose2D.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-memory-recorder";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        here = "packages/dimos-core/crates/dimos-memory-recorder";
        # The crate and the .lcm files at their repo-relative places, so messages!' dir resolves.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here}
          cp -r ${own}/. $out/${here} && chmod -R u+w $out
          ${addMessages "$out/packages/dimos-core/msgs" inputs}
        '';
        # messages!' dir points outside the crate's folder, so it builds from the whole src.
        fromWholeSrc = crate: pkgs.lib.optionalAttrs (crate.crateName == name) { inherit src; workspace_member = here; };

        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; cargoToml = "${here}/Cargo.toml"; };

        sysOverrides = {
          libsqlite3-sys = _: {
            buildInputs = [ pkgs.sqlite ];
            nativeBuildInputs = [ pkgs.pkg-config ];
            LIBSQLITE3_SYS_USE_PKG_CONFIG = "1";
          };
          turbojpeg-sys = _: {
            nativeBuildInputs = [ pkgs.cmake pkgs.nasm ];
            dontUseCmakeConfigure = true;
          };
        };

        ours = [ name "dimos-module" "dimos-module-macros" ];
        callWith = mode: import generated {
          inherit pkgs;
          buildRustCrateForPkgs = cratePkgs:
            let build = cratePkgs.buildRustCrate.override {
                  # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                  defaultCrateOverrides = cratePkgs.defaultCrateOverrides // sysOverrides // { stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; }; };
                };
            in crate: build (crate // fromWholeSrc crate // pkgs.lib.optionalAttrs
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

        devShells.default = pkgs.mkShell {
          packages = rustTools
            ++ [ pkgs.cmake pkgs.nasm pkgs.pkg-config pkgs.sqlite pkgs.sqlite.dev ]
            ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isDarwin [ pkgs.libiconv ];
          LIBSQLITE3_SYS_USE_PKG_CONFIG = "1";
        };
      });
}
