{ pkgs, ... }:
{
  tests.preRun = "export DIMOS_MODULE_FIXTURES=${import ../usd-fixtures.nix { inherit pkgs; }}";
}
