{ pkgs, ... }:
{
  tests = {
    # LCM needs multicast, which the build sandbox has no network for; cargo test still runs it.
    skip = [ "parts_and_the_m20_are_fetched_over_lcm" ];
    preRun = "export DIMOS_MODULE_FIXTURES=${import ../usd-fixtures.nix { inherit pkgs; }}";
  };
}
