{ pkgs, ... }:
{
  # The package is the Python extension module; the tests build without it.
  features = [ "python" ];
  # A build sandbox has no GPU: the casts are tested where one is (cargo test on a machine with Vulkan or Metal).
  tests.skip = [ "casts" ];
  crateOverrides = {
    # pyo3's build script reads an interpreter's version; abi3 makes the extension load in any Python from 3.10.
    pyo3-build-config = attrs: {
      nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.python3 ];
    };
  };
}
