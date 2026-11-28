# `dimos-sim <blueprint> [args]`: a MuJoCo sim blueprint from an installed (nix) dimos,
# with its LFS data in the store.
# dataNames: the data/.lfs archives to put in the store, each its own path so a lazily
# fetched store (trynix) only downloads the ones a blueprint opens
{ pkgs, env, python, src, dataNames ? [ "go2_sim" ] }:
let
  # an LFS pointer names its object's sha256, so the fetch is pinned by the pointer itself;
  # the object store hands out presigned URLs, so ask the LFS batch API for one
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
  # GitPython (a dimos dependency) needs a git binary at import time
  # dimos's system configurators run prlimit, sysctl and ip (as root) to raise limits
  runtimeInputs = [ pkgs.coreutils pkgs.gitMinimal ]
    ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isLinux [ pkgs.util-linux pkgs.procps pkgs.iproute2 ];
  text = (''
  # dimos treats a directory holding .git as its project root and keeps data/ and logs/ there,
  # so give it a writable one whose dimos/ and data/ are the store's
  root="''${DIMOS_SIM_ROOT:-''${TMPDIR:-/tmp}/dimos-sim-root}"
  mkdir -p "$root/.git" "$root/data"
  ln -sfn ${env}/${python.sitePackages}/dimos "$root/dimos"
  for entry in ${data}/*; do
    ln -sfn "$entry" "$root/data/$(basename "$entry")"
  done
  export PYTHONPATH="$root''${PYTHONPATH:+:$PYTHONPATH}"
  # pydantic's plugin lookup reads every installed package's entry_points.txt, which on a
  # lazily fetched store (trynix) downloads every package
  export PYDANTIC_DISABLE_PLUGINS="''${PYDANTIC_DISABLE_PLUGINS:-__all__}"
'' + pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
  # the mujoco viewer: nixpkgs' glfw (it finds X11/wayland), and libglvnd, which loads the
  # driver from /run/opengl-driver as on NixOS
  export PYGLFW_LIBRARY="''${PYGLFW_LIBRARY:-${pkgs.glfw}/lib/libglfw.so}"
  export LD_LIBRARY_PATH="${pkgs.libglvnd}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
'' + ''
  if [ $# -eq 0 ] || [ "''${1#-}" != "$1" ]; then
    echo "usage: dimos-sim <blueprint> [dimos run flags], e.g. dimos-sim go2-sim --viewer none" >&2
    exit 2
  fi
  exec ${env}/bin/dimos run "$@"
'');
}
