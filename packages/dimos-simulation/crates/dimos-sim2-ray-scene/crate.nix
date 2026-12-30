{ pkgs, lib, ... }:
{
  # The package is the Python extension module; the tests build without it.
  features = [ "python" ];
  crateOverrides = {
    # Its library links Embree 4. On macOS the extension leaves Python's own symbols to the interpreter that loads it (.cargo/config.toml does the same for cargo and maturin).
    dimos-sim2-ray-scene = attrs: {
      buildInputs = (attrs.buildInputs or [ ]) ++ [ pkgs.embree ];
    } // lib.optionalAttrs pkgs.stdenv.hostPlatform.isDarwin {
      extraRustcOpts = (attrs.extraRustcOpts or [ ]) ++ [ "-C" "link-arg=-undefined" "-C" "link-arg=dynamic_lookup" ];
    };
    # pyo3's build script reads an interpreter's version; abi3 makes the extension load in any Python from 3.10.
    pyo3-build-config = attrs: {
      nativeBuildInputs = (attrs.nativeBuildInputs or [ ]) ++ [ pkgs.python3 ];
    };
  };
}
