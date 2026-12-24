# Installing the DDS transport

The `dds` extra of `dimos-core` provides Data Distribution Service (DDS) transport via [Eclipse Cyclone DDS](https://cyclonedds.io/docs/cyclonedds-python/latest/). For Python 3.10 through 3.14, the `cyclonedds` wheels bundle the C library on Linux x86_64, macOS (Intel and Apple silicon) and Windows x86_64.

In a checkout, the default `uv sync` installs DDS for tests on those platforms. To add it to a `dimos-core` environment, use the `dds` extra.

```bash
uv sync --package dimos-core --extra dds --inexact
```

## Linux arm64

CycloneDDS does not publish Linux arm64 wheels. The Python package builds its C extensions against a local CycloneDDS installation. Ubuntu's `cyclonedds-dev` package is too old, so build the C library from the same release as the `cyclonedds` package in `uv.lock`.

```bash
sudo apt install -y build-essential cmake git
git clone --depth 1 -b 11.1.1 https://github.com/eclipse-cyclonedds/cyclonedds cyclonedds-src
cmake -S cyclonedds-src -B cyclonedds-src/build -DCMAKE_INSTALL_PREFIX="$PWD/cyclonedds-11" \
    -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF
cmake --build cyclonedds-src/build --target install -j"$(nproc)"
export CYCLONEDDS_HOME="$PWD/cyclonedds-11"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib:${LD_LIBRARY_PATH:-}"
uv sync --package dimos-core --extra dds --inexact
```

`CYCLONEDDS_HOME` and `LD_LIBRARY_PATH` must stay set at runtime. Persist with one of:

```bash
# Per-venv (auto-set on `source .venv/bin/activate`)
cat >> .venv/bin/activate <<EOF
export CYCLONEDDS_HOME="$PWD/cyclonedds-11"
export LD_LIBRARY_PATH="\$CYCLONEDDS_HOME/lib:\${LD_LIBRARY_PATH:-}"
EOF
```

```bash
# Global (every shell)
cat >> ~/.bashrc <<EOF
export CYCLONEDDS_HOME="$PWD/cyclonedds-11"
export LD_LIBRARY_PATH="\$CYCLONEDDS_HOME/lib:\${LD_LIBRARY_PATH:-}"
EOF
```
