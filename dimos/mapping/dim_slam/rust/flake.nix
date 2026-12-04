{
  description = "dimSLAM native module for DimOS: the dim_slam library behind an LCM wrapper";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    cu-vslam-rs.url = "github:jeff-hykin/cu_vslam_rs";
    cu-vslam-rs.inputs.nixpkgs.follows = "nixpkgs";
    cu-vslam-rs.inputs.flake-utils.follows = "flake-utils";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Twist = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/geometry_msgs/Twist.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/geometry_msgs/TwistWithCovariance.lcm"; flake = false; };
    lcm-nav_msgs-Odometry = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/nav_msgs/Odometry.lcm"; flake = false; };
    lcm-sensor_msgs-CameraInfo = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/sensor_msgs/CameraInfo.lcm"; flake = false; };
    lcm-sensor_msgs-Image = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/sensor_msgs/Image.lcm"; flake = false; };
    lcm-sensor_msgs-Imu = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/sensor_msgs/Imu.lcm"; flake = false; };
    lcm-sensor_msgs-RegionOfInterest = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/67e25c770762120ffbdc0b279273a22a2eec704f/dimos/messages/sensor_msgs/RegionOfInterest.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, cu-vslam-rs, ... }@inputs:
    flake-utils.lib.eachSystem [ "aarch64-linux" "x86_64-linux" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dim-slam-module";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "result-thor" "__pycache__" ]; };
        # messages! reads dimos .lcm files from <crate>/dimos/messages in a Nix build: put each lcm-<package>-<Type> input there.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/dimos/messages/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        src = pkgs.runCommand "${name}-src" { } ''
          cp -r ${own} $out && chmod -R u+w $out
          ${addMessages "$out" inputs}
        '';

        generated = crate2nix.tools.${system}.generatedCargoNix { inherit name src; };

        sdkPackages = nixpkgs.lib.filterAttrs
          (n: _: nixpkgs.lib.hasPrefix "sdk-" n)
          cu-vslam-rs.packages.${system};
        variants = map (nixpkgs.lib.removePrefix "sdk-") (builtins.attrNames sdkPackages);

        ours = [ name "dimos-module" "dimos-module-macros" ];
        callWith = variant: mode:
          let sdkPackage = sdkPackages."sdk-${variant}"; in
          import generated {
            inherit pkgs;
            buildRustCrateForPkgs = cratePkgs:
              let build = cratePkgs.buildRustCrate.override {
                    defaultCrateOverrides = cratePkgs.defaultCrateOverrides // {
                      # stabby-macros writes the builder's core count (NUM_JOBS) into its code; one value makes every machine's copy match.
                      stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; };
                      # cu_vslam_rs's build.rs compiles its shim against this SDK.
                      cu_vslam_rs = _: { CUVSLAM_SDK_DIR = sdkPackage; };
                      dim-slam-module = _: { DEP_CUVSLAM_LIB_DIR = "${sdkPackage}/lib"; };
                    };
                  };
              in crate: build (crate // pkgs.lib.optionalAttrs
                (mode != null && builtins.elem crate.crateName ours)
                (pkgs.lib.optionalAttrs (mode == "lint") {
                  useClippy = true;
                  capLints = "forbid";
                  extraRustcOpts = (crate.extraRustcOpts or [ ]) ++ [ "-D" "warnings" ];
                }));
          };
        buildOf = called:
          if called ? rootCrate then called.rootCrate.build
          else called.workspaceMembers.${name}.build;

        # Upstream's CPU-fallback SDK for the host CPU; nix cannot see a GPU, so sdk_variant() picks a machine's own variant.
        hostVariant = { x86_64-linux = "x86_64"; aarch64-linux = "aarch64"; }.${system};
      in {
        packages = nixpkgs.lib.genAttrs variants (v: buildOf (callWith v null)) // {
          default = buildOf (callWith hostVariant null);
          lint = (buildOf (callWith hostVariant "lint")).override {
            runTests = true;
            testCrateFlags = [ "--list" ];
          };
          tests = (buildOf (callWith hostVariant "test")).override { runTests = true; };
        };
        checks.lint = self.packages.${system}.lint;
        checks.tests = self.packages.${system}.tests;

        devShells.default = pkgs.mkShellNoCC {
          packages = [ pkgs.cargo pkgs.rustc pkgs.clippy pkgs.rustfmt ];
        };
      });
}
