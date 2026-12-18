# The package is the dimos-transport-recorder binary, which the zenoh feature builds.
{ ... }:
{
  features = [ "zenoh" ];
  # It reads cargo metadata, and the sandbox has no cargo, workspace or registry.
  tests.skip = [ "zenoh_is_built_without_transport_compression" ];
}
