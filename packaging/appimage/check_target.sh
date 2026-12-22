#!/usr/bin/env bash
# Checks the image tree on its target. build.sh runs this in a target Ubuntu
# container that has the documented packages and no network. The tree is at /app.

set -euo pipefail

# Libraries of optional features, which the target does not have: the NVIDIA driver,
# TensorRT and RDMA networking.
readonly OPTIONAL='^lib(cuda|nvinfer|nvonnxparser|mlx5|rdmacm|ibverbs)[.]so([.]|$)'

arch="$(uname -m)"
# A generic ARM runner has no JetPack. Only these native modules may use its libraries.
report_missing() {
  local file="$1" deps="$2" optional="$3"
  case "$arch:$file" in
    aarch64:/app/opt/native/dim_slam/*)
      optional+='|^lib(cudart|cublas(Lt)?|nvJitLink)[.]so[.]13$|^lib(cusparse|cusolver)[.]so[.]12$' ;;
    aarch64:/app/opt/native/v4l2_camera/*)
      optional+='|^libnvbuf(surface|surftransform)[.]so[.]1[.]0[.]0$' ;;
  esac
  awk -v file="$file" -v optional="$optional" \
    '/not found/ && !($2 == "=>" && $3 == "not" && $1 ~ optional) {print file ": " $0}' <<< "$deps"
}

export LD_LIBRARY_PATH=/app/usr/lib
export LC_ALL=C
# Native executables must resolve their whole dependency tree from their installed path.
for binary in /app/opt/native/*/bin/* /app/usr/bin/deno /app/opt/python/bin/python3; do
  if ! deps="$(ldd "$binary" 2>&1)"; then
    printf '%s\n%s\n' "$binary" "$deps" >&2
    exit 1
  fi
  missing="$(report_missing "$binary" "$deps" '^$')"
  [[ -z "$missing" ]] || { echo "$missing" >&2; exit 1; }
done

# Some wheels load their own libraries before importing extensions. Give ldd
# those package-specific paths, then exercise the real loaders in fresh processes.
site="$(/app/opt/python/bin/python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
cuda_dirs=("$site"/nvidia/*/lib)
cuda_path="$(IFS=:; echo "${cuda_dirs[*]}")"
missing="$(find /app -type f \( -name '*.so' -o -name '*.so.*' -o -executable \) -print0 |
  while IFS= read -r -d '' file; do
    [[ "$(head -c 4 "$file" | tr -d '\0')" == $'\x7fELF' ]] || continue
    paths="$LD_LIBRARY_PATH"
    case "$file" in
      "$site"/*.libs/*) paths+=":${file%/*}" ;;
      "$site"/cmeel.prefix/*) paths+=":$site/cmeel.prefix/lib" ;;
      "$site"/mujoco/*) paths+=":$site/mujoco" ;;
      "$site"/onnxruntime/*) paths+=":$cuda_path" ;;
      "$site"/open3d/*) paths+=":$site/open3d:$site/torch/lib:$cuda_path" ;;
      "$site"/torchvision/*) paths+=":$site/torch/lib:$cuda_path" ;;
      */lib-dynload/_tkinter.*) paths+=":/app/opt/python/lib" ;;
    esac
    if ! deps="$(LD_LIBRARY_PATH="$paths" ldd "$file" 2>&1)"; then
      [[ "$deps" == *"not a dynamic executable"* ]] || printf '%s: %s\n' "$file" "$deps"
      continue
    fi
    [[ "$deps" == *"not found"* ]] || continue
    report_missing "$file" "$deps" "$OPTIONAL"
  done)"
if [[ -n "$missing" ]]; then
  echo "These binaries need a library that the target does not have:"
  echo "$missing"
  exit 1
fi
modules=(av cv2 ctranslate2 gtsam mujoco onnxruntime open3d PIL.Image pinocchio
  pygame scipy.linalg shapely tkinter torchvision)
if [[ "$arch" == x86_64 ]]; then
  modules+=(pydrake.all pxr.Usd)
  threading_layer=tbb
else
  threading_layer=omp
  /app/AppRun bundle-exec python3 -c 'import torch, onnxruntime as ort
assert torch.version.cuda is None
assert "CUDAExecutionProvider" not in ort.get_available_providers()'
fi
for module in "${modules[@]}"; do
  /app/AppRun bundle-exec python3 -c "import $module"
done
NUMBA_THREADING_LAYER="$threading_layer" /app/AppRun bundle-exec python3 -c \
  'import numba, os; numba.get_num_threads(); assert numba.threading_layer() == os.environ["NUMBA_THREADING_LAYER"]'
echo "native executables and Python package loaders passed"

/app/AppRun --help > /dev/null
/app/AppRun list > /dev/null
echo "dimos --help and dimos list run"
# Runs a search with the A* extension of the installed wheel of dimos-astar.
/app/AppRun bundle-exec python3 /astar_smoke.py
# Starts the relay from the installed wheel of dimos-web and fetches the cockpit from it.
/app/AppRun bundle-exec python3 /web_smoke.py

# Some blueprints open LCM while importing. A network-isolated container has
# loopback but no multicast route.
export LCM_DEFAULT_URL=memq://
timeout 300 /app/AppRun --viewer none --simulation run unitree-go2 --daemon
timeout 300 /app/AppRun restart
/app/AppRun stop
echo "dimos --simulation run unitree-go2 starts, restarts and stops"

export MUJOCO_GL=egl OPENAI_API_KEY=offline-test
# The foreground run enters the registry after the modules and relay are ready.
timeout 300 /app/AppRun --viewer none --simulation run unitree-go2 --local-relay &
foreground=$!
until /app/AppRun status | grep -q 'Blueprint: unitree-go2'; do
  kill -0 "$foreground"
  sleep 1
done
/app/AppRun stop
wait "$foreground"

for blueprint in go2-sim-nav unitree-go2-agentic; do
  timeout 300 /app/AppRun --viewer none --simulation run "$blueprint" --daemon
  /app/AppRun status
  /app/AppRun log -n 1
  /app/AppRun stop
done
/app/AppRun bundle-exec python3 -c 'from dimos.stream.audio.stt.node_whisper import WhisperNode; WhisperNode()'
