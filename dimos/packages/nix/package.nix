# A package's flake outputs per system: legacyPackages.dimos.modules.<entry point> (its rust crate's binaries, else its python distribution), .messages.<message> (the .lcm with its python and C++), .python and packages.default (the python distribution).
{ nixpkgs, pyproject-nix, lcm }:
{
  # the package's folder (./.) and where it sits under dimos/packages
  src
, path
  # its rust crates' folders, under src: native modules' binaries, or python extensions its distribution ships
, rust ? [ ]
  # the package flakes its dimos-* python dependencies come from, and the dependencies left out
, siblings ? [ ]
, skip ? [ ]
  # its folders of .lcm messages, relative to src (a folder outside it is copied into the tree where it sits in the repository)
, messages ? [ ]
  # its folders of data files its distribution ships (scene files), relative to src (a folder outside it is copied into the tree where it sits in the repository)
, data ? [ ]
  # the package flakes in its subfolders, whose outputs are its outputs too
, children ? [ ]
}:
let
  inherit (nixpkgs) lib;
  pin = import ./workspace.nix;
  systems = [ "aarch64-darwin" "x86_64-darwin" "aarch64-linux" "x86_64-linux" ];
  pyproject = builtins.fromTOML (builtins.readFile (src + "/pyproject.toml"));
  entryPoints = pyproject.project.entry-points."dimos.blueprints" or { };
  manifests = map (crate: builtins.fromTOML (builtins.readFile (src + "/${crate}/Cargo.toml"))) rust;
  # the python class a native module wraps -> the crate whose binary it runs
  native = lib.listToAttrs (lib.concatMap
    (manifest: lib.mapAttrsToList (_: module: lib.nameValuePair module.python manifest.package.name) (manifest.package.metadata.dimos.module or { }))
    manifests);
  lcmFiles = lib.concatMap
    (dir: map (file: { package = baseNameOf dir; name = lib.removeSuffix ".lcm" file; file = src + "/${dir}/${file}"; })
      (lib.filter (lib.hasSuffix ".lcm") (builtins.attrNames (builtins.readDir (src + "/${dir}")))))
    messages;

  outputsFor = system:
    let
      pkgs = nixpkgs.legacyPackages.${system};
      raw = file: pkgs.fetchurl { url = "https://raw.githubusercontent.com/dimensionalOS/dimos/${pin.commit}/${file}"; hash = pin.files.${file}; };

      # Rust: native/rust/default.nix over the whole workspace at the pinned commit with this package's crates from its own folder, so every package shares each dependency's build.
      cargoWorkspace = (builtins.fromTOML (builtins.readFile (raw "Cargo.toml"))).workspace;
      members = cargoWorkspace.members;
      checkout = pkgs.fetchgit {
        url = "https://github.com/dimensionalOS/dimos.git";
        rev = pin.commit;
        hash = pin.members;
        sparseCheckout = members ++ [ "native/rust" "dimos/messages" ] ++ cargoWorkspace.metadata.dimos.messages or [ ];
      };
      workspace = pkgs.runCommand "dimos-rust-workspace" { } (''
        cp -r ${checkout} $out && chmod -R u+w $out
        ${lib.concatMapStrings (file: "cp ${raw file} $out/${file}\n") [ "Cargo.toml" "Cargo.lock" "crate-hashes.json" ]}
      '' + lib.concatMapStrings (crate: ''
        rm -rf $out/dimos/packages/${path}/${crate} && cp -r ${src + "/${crate}"} $out/dimos/packages/${path}/${crate}
      '') rust);
      crates = import (workspace + "/native/rust/default.nix") { inherit system; };
      # a crate's crate.nix `systems`, read without building anything
      builtHere = crate: builtins.elem system ((lib.optionalAttrs (builtins.pathExists (src + "/${crate}/crate.nix"))
        (import (src + "/${crate}/crate.nix") { inherit pkgs lib system; inputs = { }; source = _: { }; })).systems or [ system ]);
      ownCrates = lib.listToAttrs (lib.concatLists (lib.zipListsWith
        (crate: manifest: lib.optional (builtHere crate) (lib.nameValuePair manifest.package.name crates.${manifest.package.name}))
        rust manifests));
      # each own crate that is a python extension (its manifest's package.metadata.dimos.extension.python) -> the .so its distribution ships
      extensions = lib.concatLists (lib.zipListsWith
        (crate: manifest: lib.optional (builtHere crate && manifest.package.metadata.dimos.extension or null != null) {
          file = "${lib.replaceStrings [ "." ] [ "/" ] manifest.package.metadata.dimos.extension.python}.abi3.so";
          library = "${crates.${manifest.package.name}.lib}/lib/lib${manifest.lib.name}${pkgs.stdenv.hostPlatform.extensions.sharedLibrary}";
        })
        rust manifests);

      # Python: setuptools from the package's pyproject.toml, dependencies by pyproject-nix's reading of it.
      python = pkgs.python313;
      environ = pyproject-nix.lib.pep508.mkEnviron python;
      uvLock = builtins.fromTOML (builtins.readFile (raw "uv.lock"));
      platform = {
        aarch64-darwin = "macosx_[0-9_]+_(arm64|universal2)";
        x86_64-darwin = "macosx_[0-9_]+_(x86_64|universal2)";
        aarch64-linux = "manylinux[0-9_]*_aarch64.*";
        x86_64-linux = "manylinux[0-9_]*_x86_64.*";
      }.${system};
      tag = "cp${lib.replaceStrings [ "." ] [ "" ] python.pythonVersion}";
      fits = wheel: builtins.match ".*-(${tag}-(${tag}|none|abi3)|py3-none)-(any|${platform})\\.whl" (baseNameOf wheel.url) != null;
      # uv.lock's newest wheel for this system
      fromLock = name:
        let
          entry = lib.last (lib.sort (a: b: lib.versionOlder a.version b.version)
            (lib.filter (package: package.name == name && lib.any fits (package.wheels or [ ])) uvLock.package));
          wheel = lib.findFirst fits null entry.wheels;
        in
        python.pkgs.buildPythonPackage {
          pname = name;
          inherit (entry) version;
          format = "wheel";
          src = pkgs.fetchurl { inherit (wheel) url; sha256 = lib.removePrefix "sha256:" wheel.hash; };
          dependencies = map (dep: available.${dep.name})
            (lib.filter (dep: !(dep ? marker) || pyproject-nix.lib.pep508.evalMarkers environ (pyproject-nix.lib.pep508.parseMarkers dep.marker)) (entry.dependencies or [ ]));
          nativeBuildInputs = lib.optional pkgs.stdenv.isLinux pkgs.autoPatchelfHook;
          buildInputs = lib.optional pkgs.stdenv.isLinux pkgs.stdenv.cc.cc.lib;
          # usd-core comes as nixpkgs' openusd, whose distribution name the check does not match
          dontCheckRuntimeDeps = true;
        };
      # lcm-loader (a messages package's import-time .lcm loader), not in nixpkgs: its wheel from PyPI
      lcmLoader = python.pkgs.buildPythonPackage rec {
        pname = "lcm-loader";
        version = "0.2.0";
        format = "wheel";
        src = pkgs.fetchPypi { pname = "lcm_loader"; inherit version format; dist = "py3"; python = "py3"; hash = "sha256-cE253qxHxbsz1voAHswmvZIr+kmNlor4RUGOLwrHb8c="; };
      };
      # nixpkgs' python packages, but dimos-* from the sibling flakes, MuJoCo 4 from uv.lock's wheels (nixpkgs' 3.4 is broken on darwin), and dimos left to the environment it is installed into.
      available = python.pkgs
        // lib.listToAttrs (map (flake: let p = flake.legacyPackages.${system}.dimos.python; in lib.nameValuePair p.pname p) siblings)
        // lib.genAttrs [ "mujoco" "mujoco-core" "mujoco-studio" "mujoco-studio-wasm" "mujoco-usd" "newton-usd-schemas" ] fromLock
        // { usd-core = python.pkgs.openusd; lcm-loader = lcmLoader; }
        // lib.genAttrs ([ "dimos" ] ++ skip) (_: null);

      lcmgen = lcm.packages.${system}.lcmgen;
      generate = out: files: "lcm-gen --python --ppath ${out} ${lib.concatStringsSep " " files}";
      # the package as it sits in the repository, since its pyproject.toml finds its code from the repository root
      tree = pkgs.runCommand "${pyproject.project.name}-tree" { } ''
        mkdir -p $out/dimos/packages/${path}
        cp -r ${builtins.path { path = src; name = "${pyproject.project.name}-source"; }}/. $out/dimos/packages/${path}/
        chmod -R u+w $out
        ${lib.concatMapStrings (dir: "mkdir -p $out/dimos/packages/${path}/${dir} && cp ${src + "/${dir}"}/*.lcm $out/dimos/packages/${path}/${dir}/\n") messages}
        ${lib.concatMapStrings (dir: "mkdir -p $out/dimos/packages/${path}/${dir} && cp -r ${src + "/${dir}"}/. $out/dimos/packages/${path}/${dir}/\n") data}
        ${lib.concatMapStrings (extension: "cp ${extension.library} $out/${extension.file}\n") extensions}
      '';
      project = pyproject-nix.lib.project.loadPyproject { projectRoot = src; };
      attrs = project.renderers.buildPythonPackage { inherit python; pythonPackages = available; };
      distribution = python.pkgs.buildPythonPackage (attrs // {
        src = tree;
        postUnpack = "sourceRoot=$sourceRoot/dimos/packages/${path}";
        dependencies = lib.filter (dep: dep != null) attrs.dependencies;
        # dimos is required at a version no nix package has (see `available`)
        dontCheckRuntimeDeps = true;
      });

      message = m: pkgs.runCommand "${m.package}-${m.name}" { nativeBuildInputs = [ lcmgen ]; } ''
        mkdir -p $out/lcm/${m.package} && cp ${m.file} $out/lcm/${m.package}/${m.name}.lcm
        ${generate "$out/python" [ "$out/lcm/${m.package}/${m.name}.lcm" ]} --cpp --cpp-hpath $out/cpp
      '';
      childOutputs = map (flake: flake.legacyPackages.${system}.dimos) children;
    in
    {
      dimos = {
        python = distribution;
        modules = lib.foldl' (all: child: all // child.modules) { } childOutputs
          // lib.mapAttrs (_: target: if native ? ${target} then ownCrates.${native.${target}} else distribution)
          (lib.filterAttrs (_: target: !(native ? ${target}) || ownCrates ? ${native.${target}}) entryPoints);
        messages = lib.foldl' (all: child: all // child.messages) { } childOutputs
          // lib.listToAttrs (map (m: lib.nameValuePair m.name (message m)) lcmFiles);
      };
    };
  perSystem = lib.genAttrs systems outputsFor;
in
{
  legacyPackages = perSystem;
  packages = lib.mapAttrs (_: outputs: { default = outputs.dimos.python; }) perSystem;
}
