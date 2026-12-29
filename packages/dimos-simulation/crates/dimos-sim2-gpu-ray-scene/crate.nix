{ ... }:
{
  # The package is the Python extension module; the tests build without it.
  features = [ "python" ];
  # A build sandbox has no GPU: every test in tests/casts.rs runs only where one is (cargo test on a machine with Vulkan or Metal).
  tests.skip = [ "casts" "hits_a_small_sphere_at_range" ];
  # pyo3-build-config's override (a Python for its build script) is dimos-sim2-ray-scene's crate.nix's: overrides are shared by the whole workspace and may not be given twice.
}
