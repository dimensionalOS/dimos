{
  description = "sim2's dev shell: Python and uv, with the GL libraries MuJoCo renders through; uv installs dimos-sim2 from the repo's one workspace";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs { inherit system; };
        # the version in the repo's .python-version, the one uv uses
        python = pkgs."python${pkgs.lib.replaceStrings [ "." ] [ "" ] (pkgs.lib.trim (builtins.readFile ../../../../.python-version))}";
        # MuJoCo renders sensors offscreen through EGL on Linux; macOS uses its own OpenGL
        glLibs = pkgs.lib.optionals pkgs.stdenv.isLinux [ pkgs.libGL pkgs.libglvnd pkgs.mesa ];
      in
      {
        # A dev shell, not a build: nothing to lint and no tests here; declared so the gate sees the flake.
        checks = {
          lint = pkgs.runCommand "sim2-lint" { } "mkdir $out";
          tests = pkgs.runCommand "sim2-tests" { } "mkdir $out";
        };
        devShells.default = pkgs.mkShell {
          packages = [ python pkgs.uv pkgs.git-lfs ] ++ glLibs;
          shellHook = ''
            ${pkgs.lib.optionalString pkgs.stdenv.isLinux ''export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath glLibs}''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"''}
            export UV_PYTHON="${python}/bin/python"
            # uv workspaces do not nest: this package is a member of the repository's workspace, so sync it from there
            uv sync --package dimos-sim2 --project "$(git rev-parse --show-toplevel)"
          '';
        };
      });
}
