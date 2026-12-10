{
  description = "Galaxea R1 Pro CAN FD native module for dimos";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    crate2nix.url = "github:nix-community/crate2nix";
    crate2nix.inputs.nixpkgs.follows = "nixpkgs";
    # The dimos messages its messages! names, and what they include: one pin per file.
    lcm-diagnostic_msgs-DiagnosticArray = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/diagnostic_msgs/DiagnosticArray.lcm"; flake = false; };
    lcm-diagnostic_msgs-DiagnosticStatus = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/diagnostic_msgs/DiagnosticStatus.lcm"; flake = false; };
    lcm-diagnostic_msgs-KeyValue = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/diagnostic_msgs/KeyValue.lcm"; flake = false; };
    lcm-geometry_msgs-Point = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/geometry_msgs/Point.lcm"; flake = false; };
    lcm-geometry_msgs-Pose = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/geometry_msgs/Pose.lcm"; flake = false; };
    lcm-geometry_msgs-PoseWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/geometry_msgs/PoseWithCovariance.lcm"; flake = false; };
    lcm-geometry_msgs-Twist = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/geometry_msgs/Twist.lcm"; flake = false; };
    lcm-geometry_msgs-TwistWithCovariance = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/geometry_msgs/TwistWithCovariance.lcm"; flake = false; };
    lcm-nav_msgs-Odometry = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/nav_msgs/Odometry.lcm"; flake = false; };
    lcm-sensor_msgs-BatteryState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/sensor_msgs/BatteryState.lcm"; flake = false; };
    lcm-sensor_msgs-Imu = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/sensor_msgs/Imu.lcm"; flake = false; };
    lcm-sensor_msgs-JointState = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/sensor_msgs/JointState.lcm"; flake = false; };
    lcm-std_msgs-Bool = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/std_msgs/Bool.lcm"; flake = false; };
    lcm-std_msgs-Float32 = { url = "file+https://raw.githubusercontent.com/dimensionalOS/dimos/66c16108abbef05ddca6518ad495145d6283249f/dimos/messages/std_msgs/Float32.lcm"; flake = false; };
  };

  outputs = { self, nix-filter, nixpkgs, flake-utils, crate2nix, ... }@inputs:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ] (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        name = "dimos-r1pro-canfd";

        own = nix-filter.lib { root = ./.; exclude = [ "target" "build" "result" "__pycache__" ]; };
        # Each lcm-<package>-<Type> input, put at <dir>/<package>/<Type>.lcm.
        addMessages = dir: lcmInputs: pkgs.lib.concatStrings (pkgs.lib.mapAttrsToList (input: file:
          let parts = pkgs.lib.splitString "-" input;
          in "install -D -m 444 ${file} ${dir}/${builtins.elemAt parts 1}/${builtins.elemAt parts 2}.lcm\n")
          (pkgs.lib.filterAttrs (input: _: pkgs.lib.hasPrefix "lcm-" input) lcmInputs));
        here = "dimos/robot/galaxea/r1pro/canfd/rust";
        # The crate and the .lcm files at their repo-relative places, so messages!' dir resolves.
        src = pkgs.runCommand "${name}-src" { } ''
          mkdir -p $out/${here}
          cp -r ${own}/. $out/${here} && chmod -R u+w $out
          ${addMessages "$out/dimos/messages" inputs}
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
              defaultCrateOverrides = cratePkgs.defaultCrateOverrides // { stabby-macros = _: { preConfigure = "export NIX_BUILD_CORES=1"; }; };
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
