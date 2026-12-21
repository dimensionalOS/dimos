#!/usr/bin/env bash
# Builds the DimOS AppImage: one file with the Python interpreter, the locked Python
# packages, the dimos wheels, the native modules, data, models and robot descriptions.
#
#   packaging/appimage/build.sh              run every stage
#   packaging/appimage/build.sh deps image   run only the named stages
#
# Run it from a clean checkout. DIMOS_APPIMAGE_OUT names the output folder (default:
# target/appimage). The result is <out>/dimos-<version>-<target>.AppImage. See README.md.

set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
readonly REPO
readonly HERE="$REPO/packaging/appimage"
readonly OUT="${DIMOS_APPIMAGE_OUT:-$REPO/target/appimage}"
readonly APPDIR="$OUT/AppDir"
readonly CACHE="$OUT/cache"
readonly WHEELS="$OUT/wheels"
readonly PY="$APPDIR/opt/python/bin/python3"

# The patch version is pinned: uv would otherwise take the newest one it knows.
readonly PYTHON_VERSION="3.14.10"
# Packages that the target must have. The library check installs exactly these.
readonly TARGET_PACKAGES="libglib2.0-0t64 libgl1 libegl1 libxcb1 libx11-6 libxext6 libsm6 libice6 libgomp1 libasound2t64 libusb-1.0-0"

# The static runtime needs no libfuse on the target, only the fusermount3 binary.
readonly RUNTIME_URL="https://github.com/AppImage/type2-runtime/releases/download/20251108"

ARCH="$(uname -m)"
readonly ARCH
# The extras of the application, packages/app. A plain install of it holds everything else.
# Both builds omit dds and the SDK of Unitree for DDS (CycloneDDS C build dependency) and yolo (AGPL).
# The image must stay below MAX_IMAGE_MB.
case "$ARCH" in
  x86_64)
    readonly TARGET_NAME="x86_64"
    readonly EXTRAS="cpu cuda scene"
    readonly TARGET_UBUNTU=26.04
    readonly MAX_IMAGE_MB=6500
    readonly LDCONFIG_TAG="x86-64"
    readonly RUNTIME_SHA256="2fca8b443c92510f1483a883f60061ad09b46b978b2631c807cd873a47ec260d"
    # Libraries the Python packages load that a stock Ubuntu desktop does not have.
    # libjack is only there because PortAudio links it.
    readonly SYSLIBS="libportaudio.so.2 libjack.so.0 libquadmath.so.0"
    # onnxruntime and onnxruntime-gpu are both locked and own the same folder.
    readonly SKIP_PACKAGES="onnxruntime"
    # dim_slam's CUDA libraries, as paths in the NVIDIA wheels (ticket 03 checked these six).
    readonly DIM_SLAM_CUDA="cublas/lib/libcublasLt.so.12 cublas/lib/libcublas.so.12 cusparse/lib/libcusparse.so.12 cusolver/lib/libcusolver.so.11 nvjitlink/lib/libnvJitLink.so.12 cuda_runtime/lib/libcudart.so.12"
    ;;
  aarch64)
    # The image only runs on a Thor with JetPack 7.2, so the file is named after it.
    readonly TARGET_NAME="thor"
    # Without scene: its usd-core dependency has no ARM wheel.
    readonly EXTRAS="cpu cuda"
    readonly TARGET_UBUNTU=24.04
    readonly MAX_IMAGE_MB=2700
    readonly LDCONFIG_TAG="AArch64"
    readonly RUNTIME_SHA256="00cbdfcf917cc6c0ff6d3347d59e0ca1f7f45a6df1a428a0d6d8a78664d87444"
    # The same for a Thor. PortAudio links libjack, Open3D loads libgfortran. libatomic was
    # for the unofficial Open3D wheel; it stays until an ARM build shows nothing loads it.
    readonly SYSLIBS="libportaudio.so.2 libjack.so.0 libatomic.so.1 libgfortran.so.5"
    readonly SKIP_PACKAGES=""
    ;;
  *)
    echo "build.sh: no settings for $ARCH yet" >&2
    exit 1
    ;;
esac

log() { printf '\n==> %s\n' "$*"; }
die() { echo "build.sh: $*" >&2; exit 1; }
# The packages share one version, and the root of the workspace has none.
project_version() { sed -n 's/^version = "\(.*\)"/\1/p' "$REPO/packages/dimos-core/python/pyproject.toml" | head -1; }
site_packages() { "$PY" -c 'import sysconfig; print(sysconfig.get_path("purelib"))'; }
# download <url> <file>: keeps no partial file.
download() { [[ -f "$2" ]] || { curl -fL -o "$2.part" "$1" && mv "$2.part" "$2"; }; }
# rows <file.tsv>: the rows below the header.
rows() { tail -n +2 "$HERE/$1"; }
# data_path <path>: a path in an unpacked archive of data.tsv, which is below the archive's hash.
data_path() { echo "$APPDIR"/opt/data/*/"$1"; }

# The pinned Deno goes into the image. It also builds the SDK and the cockpit, which
# the wheel build of dimos-web copies. These are the commands of .github/actions/build-cockpit.
stage_web() {
  log "web: Deno, SDK and cockpit builds"
  local version zip
  version="$(sed -n 's/^DENO_VERSION = "\(.*\)"$/\1/p' "$REPO/packages/dimos-core/python/dimos/utils/deno.py")"
  [[ -n "$version" ]] || die "no DENO_VERSION in packages/dimos-core/python/dimos/utils/deno.py"
  zip="$CACHE/deno-$version-$ARCH.zip"
  download "https://github.com/denoland/deno/releases/download/$version/deno-$ARCH-unknown-linux-gnu.zip" "$zip"
  mkdir -p "$APPDIR/usr/bin"
  unzip -o -q "$zip" deno -d "$APPDIR/usr/bin"
  (
    # vite and friends stay in a cache outside the image.
    export PATH="$APPDIR/usr/bin:$PATH" DENO_DIR="$CACHE/deno-build"
    cd "$REPO/web" && deno install --frozen
    cd "$REPO/web/sdk" && deno task build
    cd "$REPO/web/cockpit" && deno task build
  )
}

stage_python() {
  log "python: uv-managed CPython $PYTHON_VERSION"
  local interpreter
  UV_PYTHON_INSTALL_DIR="$CACHE/python" uv python install --no-bin "$PYTHON_VERSION"
  interpreter="$(UV_PYTHON_INSTALL_DIR="$CACHE/python" uv python find --managed-python "$PYTHON_VERSION")"
  interpreter="$(readlink -f "$interpreter")"
  rm -rf "$APPDIR/opt/python"
  mkdir -p "$APPDIR/opt"
  cp -a "$(dirname "$(dirname "$interpreter")")" "$APPDIR/opt/python"
  # The marker would make uv refuse to install into this interpreter.
  rm -f "$APPDIR"/opt/python/lib/python*/EXTERNALLY-MANAGED
  "$PY" --version
}

stage_wheel() {
  log "wheel: the application, the packages and the PyO3 extensions"
  local manifest module
  rm -rf "$WHEELS"
  # The wheel of dimos-robots holds the meshes of the M20, which are in Git LFS. The check
  # stage refuses a pointer in the image.
  git -C "$REPO" lfs pull --include="packages/*/python/**" --exclude=""
  # CIBUILDWHEEL: the setup.py of dimos-astar drops -march=native, so the A* extension runs
  # on every CPU.
  CIBUILDWHEEL=1 uv build --all-packages --wheel --python "$PY" --out-dir "$WHEELS" "$REPO"
  # Found the same way as bin/pyo3-extensions, with its own target folder per module.
  "$PY" "$REPO/bin/pyo3-extensions" --list | while read -r manifest module; do
    MATURIN_PEP517_ARGS="--target-dir $CACHE/pyo3/$module" \
      uv build --wheel --python "$PY" --out-dir "$WHEELS" "$REPO/$(dirname "$manifest")" < /dev/null
  done
  ls "$WHEELS"
}

stage_deps() {
  log "deps: locked Python packages, then the wheels"
  local name args=()
  for name in $EXTRAS; do args+=(--extra "$name"); done
  for name in $SKIP_PACKAGES; do args+=(--no-install-package "$name"); done
  # copy: files in the image must not be hard links into uv's cache.
  UV_PROJECT_ENVIRONMENT="$APPDIR/opt/python" UV_LINK_MODE=copy \
    uv sync --project "$REPO" --python "$PY" --frozen --no-default-groups --no-install-workspace --package app "${args[@]}"
  UV_LINK_MODE=copy uv pip install --python "$PY" --no-deps "$WHEELS"/*.whl
  relocate_scripts
  "$PY" -P -c 'import dimos.navigation.go2.replanning_a_star.min_cost_astar_ext'
  "$PY" "$REPO/bin/pyo3-extensions" --list | while read -r _ name; do "$PY" -P -c "import $name"; done
}

# Console scripts start with the build folder's absolute path. Make it relative, so
# the tree runs from any folder.
relocate_scripts() {
  local script
  for script in "$APPDIR"/opt/python/bin/*; do
    [[ -f "$script" && ! -L "$script" ]] || continue
    head -c 2 "$script" | grep -q '^#!' || continue
    head -n 1 "$script" | grep -q "$APPDIR" || continue
    # The same launcher uv writes for `uv venv --relocatable`.
    sed -i "1c #!/bin/sh\n'''exec' \"\$(dirname -- \"\$(realpath -- \"\$0\")\")\"/'python3' \"\$0\" \"\$@\"\n' '''" "$script"
  done
}

# The relay runs offline from the module cache made here.
stage_relay() {
  log "relay: Deno module cache"
  local web
  web="$("$PY" -P -c 'from dimos.web.relay_bridge.locate import find_web_dir; print(find_web_dir())')"
  [[ "$web" == "$APPDIR"/* ]] || die "the relay was found outside the image: $web"
  rm -rf "$APPDIR/opt/deno-dir"
  DENO_DIR="$APPDIR/opt/deno-dir" "$APPDIR/usr/bin/deno" cache --frozen --node-modules-dir=none \
    --config "$web/deno.json" "$web/relay/main.ts"
}

# Native modules are Nix builds: result/bin/<name> names a loader and libraries in
# /nix/store. The image gets a copy with the system loader and, next to it, every
# library that is not part of glibc. The layout is the one DIMOS_NATIVE_DIR reads:
# <name>/bin/<name>.
stage_native() {
  log "native: Nix-built module binaries"
  "$REPO/bin/native-modules" --build
  if [[ "$ARCH" == x86_64 ]]; then
    (cd "$REPO/packages/dimos-mapping/crates/dim-slam-module" && nix build -L -f ../../../dimos-core/crates dim-slam-module.x86_64-cuda12)
  fi
  bash "$HERE/native.sh" "$OUT"
  if [[ "$ARCH" == x86_64 ]]; then link_cuda; fi
}

# dim_slam's Nix build brings its own CUDA. The NVIDIA wheels hold the same libraries,
# so the image keeps the wheels' copy and links to it.
link_cuda() {
  local lib site dest="$APPDIR/opt/native/dim_slam/lib"
  site="$(site_packages)"
  for lib in $DIM_SLAM_CUDA; do
    [[ -f "$dest/$(basename "$lib")" ]] || die "dim_slam no longer loads $(basename "$lib")"
    [[ -f "$site/nvidia/$lib" ]] || die "no NVIDIA wheel has $lib"
    ln -sfr "$site/nvidia/$lib" "$dest/$(basename "$lib")"
    sed -i "/^dim_slam\t$(basename "$lib")\t/d" "$OUT/native-libraries.tsv"
  done
}

stage_syslibs() {
  log "syslibs: system libraries from the build machine"
  local soname path site
  site="$(site_packages)"
  rm -rf "$APPDIR/usr/lib"
  mkdir -p "$APPDIR/usr/lib"
  : > "$OUT/system-libraries.tsv"
  for soname in $SYSLIBS; do
    # No early exit in awk: ldconfig would die of SIGPIPE and pipefail would stop the build.
    path="$(ldconfig -p | awk -v soname="$soname" -v tag="$LDCONFIG_TAG" '$1 == soname && index($0, tag) && !seen++ {print $NF}')"
    [[ -n "$path" ]] || die "$soname is not installed on this machine"
    cp -L "$path" "$APPDIR/usr/lib/$soname"
    printf '%s\t%s\n' "$soname" "$(dpkg -S "$(readlink -f "$path")" | cut -d: -f1)" >> "$OUT/system-libraries.tsv"
  done
  # Only the x86 Numba wheel has a TBB backend. It loads TBB by soname.
  if [[ "$ARCH" == x86_64 ]]; then
    ln -sr "$site/open3d/libtbb.so.12" "$APPDIR/usr/lib/libtbb.so.12"
  fi
  # sitecustomize.py makes ctypes.util.find_library see the bundled libraries.
  cp "$HERE/sitecustomize.py" "$site/"
  ls "$APPDIR/usr/lib"
}

# check_data.py stops the build while a row of data.tsv is not reviewed, or while the code
# does not name its archive. Each archive is unpacked into opt/data/<hash>, the layout that
# DIMOS_DATA_DIR reads. The hash is the first 32 digits of the archive's SHA-256.
stage_data() {
  log "data: the reviewed archives of the data bucket"
  local url hashes sha256 archive
  url="$(sed -n 's/^DATA_URL = "\(.*\)"$/\1/p' "$REPO/packages/dimos-core/python/dimos/utils/data.py")"
  [[ -n "$url" ]] || die "no DATA_URL in packages/dimos-core/python/dimos/utils/data.py"
  hashes="$("$PY" "$HERE/check_data.py" --build-inputs)"
  rm -rf "$APPDIR/opt/data"
  while read -r sha256; do
    archive="$CACHE/data-$sha256.tar.gz"
    download "$url/${sha256:0:32}.tar.gz" "$archive"
    echo "$sha256  $archive" | sha256sum --check --quiet
    mkdir -p "$APPDIR/opt/data/${sha256:0:32}"
    tar -xzf "$archive" -C "$APPDIR/opt/data/${sha256:0:32}" --warning=no-unknown-keyword
  done <<<"$hashes"
  add_data_notices
  /usr/bin/du -sh "$APPDIR/opt/data"
}

# Licence files for the archives that hold none. THIRD_PARTY.md lists them.
add_data_notices() {
  cp "$HERE/notices/groot.LICENSE" "$(data_path groot)/LICENSE"
  echo 'Licensed by NVIDIA Corporation under the NVIDIA Open Model License' > "$(data_path groot)/Notice.txt"
  cp "$HERE/notices/piper.LICENSE" "$(data_path piper)/LICENSE"
  cp "$(data_path go2_sim)/unitree_go2/LICENSE" "$(data_path g1_urdf)/LICENSE"
  cp "$(data_path xarm7)/LICENSE" "$(data_path xarm6)/LICENSE"
  cp "$(data_path dual_openyam_abc_box_v2)/I2RT_YAM_LICENSE" "$(data_path yam_description)/i2rt/LICENSE"
  cp /usr/share/common-licenses/Apache-2.0 "$(data_path yam_description)/LICENSE"
  cp "$(site_packages)"/edgetam_dimos-*.dist-info/licenses/LICENSE "$(data_path models_edgetam)/LICENSE"
}

# A Hugging Face cache with the models of models.tsv, each at its pinned commit.
stage_models() {
  log "models: Hugging Face cache"
  local repo revision
  rm -rf "$APPDIR/opt/models"
  rows models.tsv | while IFS=$'\t' read -r repo revision _; do
    HF_HOME="$APPDIR/opt/models" "$PY" -P -c 'import sys
from pathlib import Path
from huggingface_hub import snapshot_download

repo, revision, cache = sys.argv[1:]
snapshot = Path(snapshot_download(repo, revision=revision, cache_dir=cache))
# Downloads by commit do not create the default-branch ref used by DimOS.
refs = snapshot.parent.parent / "refs"
refs.mkdir(exist_ok=True)
(refs / "main").write_text(revision)
offline = snapshot_download(repo, cache_dir=cache, local_files_only=True)
if Path(offline) != snapshot or snapshot.name != revision:
    sys.exit(f"{repo}: offline lookup did not resolve to {revision}")
print(offline)' "$repo" "$revision" "$APPDIR/opt/models/hub"
  done
  # Download bookkeeping, not part of the cache that is read.
  rm -rf "$APPDIR/opt/models/hub/.locks" "$APPDIR/opt/models/xet"
  /usr/bin/du -sh "$APPDIR/opt/models"
}

# The robot descriptions of robot_descriptions.tsv, in the layout that
# DIMOS_ROBOT_ASSETS_DIR reads. DimOS's own cache code makes the checkouts.
stage_robots() {
  log "robots: robot descriptions"
  local url ref site
  site="$(site_packages)"
  rm -rf "$APPDIR/opt/robot_assets"
  rows robot_descriptions.tsv | while IFS=$'\t' read -r url ref _; do
    grep -rqF "$ref" "$site/dimos/robot" || die "no robot config names $url at $ref any more"
    "$PY" -P -c 'import sys
from dimos.robot.assets.git_cache import GitAssetCache
print(GitAssetCache(sys.argv[1]).resolve(sys.argv[2], sys.argv[3]))' "$APPDIR/opt/robot_assets" "$url" "$ref"
  done
  # Only the files are read: no lock files, no Git history.
  rm -rf "$APPDIR/opt/robot_assets/locks"
  find "$APPDIR/opt/robot_assets/sources" -mindepth 3 -maxdepth 3 -name .git -exec rm -rf {} +
  /usr/bin/du -sh "$APPDIR/opt/robot_assets"
}

stage_licences() {
  log "licences: attribution and the tables of what the image redistributes"
  local package
  rm -rf "$APPDIR/licences"
  mkdir -p "$APPDIR/licences"
  cp "$REPO/LICENSE" "$HERE/THIRD_PARTY.md" "$HERE"/{data,models,robot_descriptions}.tsv \
    "$OUT"/{native,system}-libraries.tsv "$APPDIR/licences/"
  cut -f2 "$OUT/system-libraries.tsv" | sort -u | while read -r package; do
    cp "/usr/share/doc/$package/copyright" "$APPDIR/licences/$package.copyright"
  done
  "$PY" "$HERE/licences.py" "$(site_packages)" "$APPDIR/licences/python-packages.tsv"
}

# The installed tree is read-only, so Python cannot write .pyc files at run time.
# checked-hash: an edited .py is noticed and wins over its .pyc.
stage_bytecode() {
  log "bytecode: compile every Python file"
  "$PY" -m compileall -q -j 0 --invalidation-mode checked-hash -s "$APPDIR" \
    "$APPDIR/opt/python/lib"
}

stage_launcher() {
  log "launcher: AppRun, desktop entry, icon"
  install -m 755 "$HERE/AppRun" "$APPDIR/AppRun"
  cp "$REPO/assets/dimensional.svg" "$APPDIR/"
  # install.sh reads the version from here.
  sed "s/@VERSION@/$(project_version)/" "$HERE/dimos.desktop" > "$APPDIR/dimos.desktop"
}

stage_check() {
  log "check: the tree before it is packed"
  local site found notice
  for notice in groot/LICENSE groot/Notice.txt piper/LICENSE g1_urdf/LICENSE xarm6/LICENSE \
    yam_description/i2rt/LICENSE yam_description/LICENSE models_edgetam/LICENSE; do
    [[ -s "$(data_path "$notice")" ]] || die "missing data notice: $notice"
  done
  site="$(site_packages)"
  if grep -rIl -e "$OUT" -e "$REPO" "$APPDIR/opt/python/bin" "$site"/*.pth; then
    die "the files above hold a build path"
  fi
  found="$(grep -l '^onnxruntime/__init__.py,' "$site"/*.dist-info/RECORD || true)"
  [[ "$(grep -c . <<<"$found")" == 1 ]] || die "site-packages/onnxruntime needs one owner, got: $found"
  found="$(find "$APPDIR" \( -path "$site/ultralytics*" -o -iname 'yolo*.pt' -o -iname 'fastsam*.pt' -o -iname 'mobileclip*' \) -print -quit)"
  [[ -z "$found" ]] || die "Ultralytics is in the image: $found"
  found="$(find "$APPDIR" -type f -name 'libcublasLt.so*')"
  if [[ "$ARCH" == x86_64 ]]; then
    [[ "$(grep -c . <<<"$found")" == 1 ]] || die "expected one libcublasLt, got: $found"
  else
    [[ -z "$found" ]] || die "Thor uses JetPack CUDA, found: $found"
  fi
  found="$(find "$APPDIR" -type f -size -1024c -exec grep -lI -m1 '^version https://git-lfs.github.com/spec/' {} +)" || true
  [[ -z "$found" ]] || die "LFS pointers instead of files: $found"
  # The target distribution with the documented packages and no network after the install.
  docker build -q -t dimos-appimage-check - <<EOF
FROM ubuntu:$TARGET_UBUNTU
RUN apt-get update && apt-get install -y --no-install-recommends $TARGET_PACKAGES && rm -rf /var/lib/apt/lists/*
EOF
  # The navigation modules use Zenoh shared-memory pools.
  docker run --rm --init --network none --shm-size=1g --ulimit memlock=-1 \
    -v "$APPDIR:/app:ro" -v "$HERE:/packaging:ro" \
    -v "$REPO/packages/dimos-astar/python/smoke.py:/astar_smoke.py:ro" \
    -v "$REPO/packages/dimos-web/python/smoke.py:/web_smoke.py:ro" dimos-appimage-check \
    bash /packaging/check_target.sh
}

stage_image() {
  log "image: squashfs + runtime"
  local runtime="$CACHE/runtime-$ARCH" image size
  image="$OUT/dimos-$(project_version)-$TARGET_NAME.AppImage"
  download "$RUNTIME_URL/runtime-$ARCH" "$runtime"
  echo "$RUNTIME_SHA256  $runtime" | sha256sum --check --quiet
  rm -f "$OUT/dimos.squashfs"
  # Keep these settings between releases: rsync onto an older image then only moves
  # what changed.
  mksquashfs "$APPDIR" "$OUT/dimos.squashfs" -comp zstd -Xcompression-level 19 -b 1M \
    -root-owned -noappend -no-progress
  cat "$runtime" "$OUT/dimos.squashfs" > "$image"
  rm "$OUT/dimos.squashfs"
  chmod 755 "$image"
  (cd "$OUT" && sha256sum "$(basename "$image")" > "$(basename "$image").sha256")
  size="$(( $(stat -c %s "$image") / 1024 / 1024 ))"
  echo "$image: $size MB"
  [[ "$size" -le "$MAX_IMAGE_MB" ]] || die "the image is $size MB, the limit is $MAX_IMAGE_MB MB"
}

readonly STAGES=(web python wheel deps relay native syslibs data models robots licences bytecode launcher check image)

main() {
  local stage
  mkdir -p "$CACHE"
  [[ $# -gt 0 ]] || set -- "${STAGES[@]}"
  for stage in "$@"; do
    [[ " ${STAGES[*]} " == *" $stage "* ]] || die "unknown stage '$stage' (stages: ${STAGES[*]})"
  done
  for stage in "$@"; do
    SECONDS=0
    "stage_$stage"
    echo "    ($stage: ${SECONDS}s)"
  done
}

main "$@"
