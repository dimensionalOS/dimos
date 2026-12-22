#!/usr/bin/env bash
# Stage built result links in the DIMOS_NATIVE_DIR layout, keeping the library inventory.
# Run after bin/native-modules --build. On x86 select the CUDA 12 dim_slam result first.
# On aarch64 the tree is for a Jetson Thor on L4T r39 (JetPack 7.2) only: it takes the
# Thor dim_slam and the r39 camera.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:?usage: native.sh OUTPUT_DIRECTORY}"
APPDIR="$OUT/AppDir"
ARCH="$(uname -m)"
die() { echo "native.sh: $*" >&2; exit 1; }
patchelf() { uvx --quiet patchelf@0.19.3.0 "$@"; }

case "$ARCH" in
  x86_64) loader=/lib64/ld-linux-x86-64.so.2 ;;
  aarch64) loader=/lib/ld-linux-aarch64.so.1 ;;
  *) die "no native loader for $ARCH" ;;
esac
mkdir -p "$OUT"
rm -rf "$APPDIR/opt/native"
: > "$OUT/native-libraries.tsv"
# One build may publish several result links; stage one variant per module.
"$REPO/bin/native-modules" --record-links | cut -d' ' -f1 | sed 's|/[^/]*$||' | sort -u |
while read -r module; do
  bindir="$REPO/$module/result/bin"
  case "$ARCH:$module" in
    aarch64:packages/dimos-mapping/crates/dim-slam-module) bindir="$REPO/$module/result-thor/bin" ;;
    aarch64:packages/dimos-hardware/crates/dimos-v4l2-camera) bindir="$REPO/$module/result-l4t-r39/libexec" ;;
  esac
  for binary in "$bindir"/*; do
    [[ -f "$binary" ]] || die "missing native binary in $bindir"
    name="$(basename "$binary")"
    dest="$APPDIR/opt/native/$name"
    mkdir -p "$dest/bin" "$dest/lib"
    # ldd resolves through the binary's own Nix loader, so the paths are the Nix ones.
    ldd "$binary" | awk '$3 ~ "^/nix/store/" && $3 !~ "-glibc-" {print $3}' |
      while read -r lib; do
        if [[ "$ARCH" == aarch64 ]]; then
          # JetPack supplies the CUDA runtime and the camera's multimedia libraries.
          case "${lib##*/}" in
            libcudart.so*|libcublas*.so*|libcusolver*.so*|libcusparse.so*|libnvJitLink.so*|libnvbuf*.so*) continue ;;
          esac
        fi
        cp -L --no-preserve=mode "$lib" "$dest/lib/"
        printf '%s\t%s\t%s\n' "$name" "$(basename "$lib")" "$(cut -d/ -f4 <<<"$lib" | cut -d- -f2-)" >> "$OUT/native-libraries.tsv"
      done
    cp -L --no-preserve=mode "$binary" "$dest/bin/$name"
    chmod 755 "$dest/bin/$name"
    rpath='$ORIGIN/../lib'
    if [[ "$ARCH" == aarch64 && "$name" == v4l2_camera ]]; then
      rpath+=:/usr/lib/aarch64-linux-gnu/nvidia
    fi
    patchelf --set-interpreter "$loader" --set-rpath "$rpath" "$dest/bin/$name"
    for lib in "$dest"/lib/*; do
      [[ ! -e "$lib" ]] || patchelf --set-rpath '$ORIGIN' "$lib"
    done
    echo "  $name: $(find "$dest/lib" -type f | wc -l) libraries"
  done
done
[[ -x "$APPDIR/opt/native/dim_slam/bin/dim_slam" ]] || die "no native modules were staged"
