{ pkgs, ... }:
{
  # The package is the Python extension module; the tests build without it.
  features = [ "python" ];
  crateOverrides = {
    dimos-sim2-ray-scene = attrs: {
      buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ];
      EMBREE_DIR = "${pkgs.embree}";
    };
    # pyo3's build script reads an interpreter's version; abi3 makes the extension load in any Python from 3.10.
    pyo3-build-config = attrs: {
      nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.python3 ];
    };
  };
}
