# The USD test fixtures (data/.lfs/dimos_module_usd_fixtures.tar.gz), fetched by their LFS object id: a checkout may hold only the pointer.
{ pkgs }:
let
  object = { oid = "0ed7b0e1aa3a0d37f5f3379b3279dafc721be4da1367186a9746d4ee987079d8"; size = 21575; };
  archive = pkgs.runCommand "dimos_module_usd_fixtures.tar.gz"
    {
      nativeBuildInputs = [ pkgs.curl pkgs.jq ];
      SSL_CERT_FILE = "${pkgs.cacert}/etc/ssl/certs/ca-bundle.crt";
      outputHashMode = "flat";
      outputHashAlgo = "sha256";
      outputHash = object.oid;
    } ''
    href=$(curl -sfS -X POST https://lfs.dimensionalos.com/dimensionalOS/dimos/objects/batch \
      -H 'Accept: application/vnd.git-lfs+json' -H 'Content-Type: application/vnd.git-lfs+json' \
      -d '${builtins.toJSON { operation = "download"; transfers = [ "basic" ]; objects = [ object ]; }}' \
      | jq -r '.objects[0].actions.download.href')
    curl -sfSL "$href" -o $out
  '';
in
pkgs.runCommand "dimos_module_usd_fixtures" { } ''
  mkdir $out && tar -xzf ${archive} -C $out --strip-components=1
''
