{ ... }:
{
  # The binary is the package. The plain crate is the planner alone.
  features = [ "module" ];
  testFeatures = [ "test-bodies" ];
}
