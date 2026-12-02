# `dimos-sim <blueprint> [args]`: a MuJoCo sim from a nix-built dimos, LFS data in the store
# one store path per data archive, so a lazy store (trynix) fetches only what a blueprint opens
{ pkgs, env, python, src, dataNames }:
let
  # pinned by the pointer's sha256; the LFS batch API hands out the presigned download URL
  lfsUrl = "https://lfs.dimensionalos.com/dimensionalOS/dimos";
  lfsArchive = name:
    let
      pointer = builtins.readFile (src + "/data/.lfs/${name}.tar.gz");
      oid = builtins.head (builtins.match ".*oid sha256:([0-9a-f]+).*" pointer);
      size = builtins.head (builtins.match ".*size ([0-9]+).*" pointer);
    in
    pkgs.runCommand "${name}.tar.gz" {
      nativeBuildInputs = [ pkgs.curl pkgs.jq ];
      SSL_CERT_FILE = "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt";
      outputHashAlgo = "sha256";
      outputHash = oid;
      outputHashMode = "flat";
    } ''
      href=$(curl -sSf -X POST ${lfsUrl}/objects/batch \
        -H 'Accept: application/vnd.git-lfs+json' -H 'Content-Type: application/vnd.git-lfs+json' \
        -d '{"operation":"download","transfers":["basic"],"objects":[{"oid":"${oid}","size":${size}}]}' \
        | jq -r '.objects[0].actions.download.href')
      curl -sSfL "$href" -o $out
    '';

  lfsData = name: pkgs.runCommand "dimos-data-${name}" { } ''
    mkdir -p $out
    tar -xzf ${lfsArchive name} -C $out
  '';

  data = pkgs.symlinkJoin { name = "dimos-sim-data"; paths = map lfsData dataNames; };
in
pkgs.writeShellApplication {
  name = "dimos-sim";
  # git for GitPython at import; prlimit, sysctl and ip for dimos's system configurators
  runtimeInputs = [ pkgs.coreutils pkgs.gitMinimal ]
    ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.util-linux pkgs.procps pkgs.iproute2 ];
  text = (''
  # a writable project root (dimos looks for .git) whose dimos/ and data/ link into the store
  root="''${DIMOS_SIM_ROOT:-''${TMPDIR:-/tmp}/dimos-sim-root}"
  mkdir -p "$root/.git" "$root/data"
  ln -sfn ${env}/${python.sitePackages}/dimos "$root/dimos"
  for entry in ${data}/*; do
    ln -sfn "$entry" "$root/data/$(basename "$entry")"
  done
  export PYTHONPATH="$root''${PYTHONPATH:+:$PYTHONPATH}"
  # pydantic's plugin lookup reads every package's entry points, downloading all of them on trynix
  export PYDANTIC_DISABLE_PLUGINS="''${PYDANTIC_DISABLE_PLUGINS:-__all__}"
'' + pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
  # mujoco viewer: nixpkgs' glfw, and libglvnd to load the GPU driver from /run/opengl-driver
  export PYGLFW_LIBRARY="''${PYGLFW_LIBRARY:-${pkgs.glfw}/lib/libglfw.so}"
  export LD_LIBRARY_PATH="${pkgs.libglvnd}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
'' + ''
  if [ $# -eq 0 ] || [ "''${1#-}" != "$1" ]; then
    echo "usage: dimos-sim <blueprint> [dimos run flags]" >&2
    exit 2
  fi
  exec ${env}/bin/dimos run "$@"
'');
}
