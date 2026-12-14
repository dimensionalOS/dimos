# The USD test fixtures, from the data bucket. The first 32 digits of the archive's sha256 are its name there, and the HASH of tests/common/fixtures.rs.
{ pkgs }:
let
  sha256 = "0ed7b0e1aa3a0d37f5f3379b3279dafc721be4da1367186a9746d4ee987079d8";
  archive = pkgs.fetchurl { url = "https://dimos-data.s3.us-east-2.amazonaws.com/${builtins.substring 0 32 sha256}.tar.gz"; inherit sha256; };
in
pkgs.runCommand "dimos_module_usd_fixtures" { } ''
  mkdir $out && tar -xzf ${archive} -C $out --strip-components=1
''
