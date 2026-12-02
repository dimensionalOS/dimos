{
  description = "dimos C++ native module ping-pong example";

  inputs = {
    nix-filter.url = "github:numtide/nix-filter";
    zenoh.url = "github:jeff-hykin/zenoh_flake";
    zenoh.inputs.nixpkgs.follows = "nixpkgs";
    zenoh.inputs.flake-utils.follows = "flake-utils";
    nixpkgs.follows = "dimos-native-cpp/nixpkgs";
    flake-utils.follows = "dimos-native-cpp/flake-utils";
    lcm-extended = {
      url = "github:jeff-hykin/lcm_extended";
      inputs.nixpkgs.follows = "nixpkgs";
      inputs.flake-utils.follows = "flake-utils";
    };
    # Generated LCM message headers, from dimos/messages/lcm.
    dimos-messages = {
      url = "github:dimensionalOS/dimos?dir=dimos/messages/cpp";
      flake = false;
    };
    # Standalone Boost.PFR, consumed by the SDK via a FetchContent source override.
    pfr = {
      url = "github:apolukhin/pfr_non_boost/2.3.2";
      flake = false;
    };
    dimos-native-cpp.url = "github:dimensionalOS/dimos?dir=native/cpp";
  };

  outputs = { self, nix-filter, nixpkgs, zenoh, flake-utils, lcm-extended, dimos-messages, pfr, dimos-native-cpp, ... }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };
        lcm = lcm-extended.packages.${system}.lcm;
        zenohc = zenoh.packages.${system}.zenoh-c;
        zenohcpp = zenoh.packages.${system}.zenoh-cpp;
      in {
        # Nothing to lint and no tests here yet; declared so the gate sees the flake.
        checks.lint = pkgs.runCommand "dimos-native-module-examples-cpp-lint" { } "mkdir $out";
        checks.tests = pkgs.runCommand "dimos-native-module-examples-cpp-tests" { } "mkdir $out";
        packages.dimos-native-module-examples-cpp = pkgs.stdenv.mkDerivation {
          pname = "dimos-native-ping-pong";
          version = "0.1.0";
          src = nix-filter.lib { root = ./.; exclude = [ "build" "target" "result" "__pycache__" ]; };

          nativeBuildInputs = [ pkgs.cmake pkgs.pkg-config ];
          buildInputs = [ lcm pkgs.glib pkgs.nlohmann_json zenohc zenohcpp ];

          cmakeFlags = [
            "-DCMAKE_POLICY_VERSION_MINIMUM=3.5"
            "-DDIMOS_MESSAGES_CPP_DIR=${dimos-messages}/dimos/messages/cpp"
            "-DFETCHCONTENT_SOURCE_DIR_PFR=${pfr}"
            # The header-only SDK lives outside this dir. A git-tree flake can
            # reach it as a path literal within the repo tree.
            "-DDIMOS_NATIVE_CPP_DIR=${dimos-native-cpp.packages.${system}.default}"
          ];
        };
      });
}
