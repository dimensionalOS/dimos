{ ... }:
{
  # The package is the Python extension module; the tests build without it.
  features = [ "python" ];
  # The Nix sandbox has no GPU. libtest matches function names, not the casts.rs filename.
  # Run these tests with cargo test on Vulkan or Metal.
  tests.skip = [
    "casts_"
    "hits_a_small_sphere_at_range"
  ];
  # pyo3-build-config's override (a Python for its build script) is dimos-sim2-ray-scene's crate.nix's: overrides are shared by the whole workspace and may not be given twice.
}
