#!/usr/bin/env bash
# Run a RoboDojo command in RoboDojo's Docker image, for ROBODOJO_LAUNCHER.
#
#   ROBODOJO_LAUNCHER=/path/to/docker_launcher.sh
#   ROBODOJO_IMAGE   RoboDojo's image, with eclipse-zenoh and msgpack added
#   ROBODOJO_DIR     the RoboDojo checkout on this machine, with its Assets
#   ROBODOJO_CACHE   optional: a folder that keeps Isaac Sim's caches between runs
#   VK_ICD_FILENAMES, VK_DRIVER_FILES   optional: the Vulkan driver file in the container,
#                    where the image's own choice does not exist on this machine
#
# The files install.py added to the checkout, the assets and the results folder are
# mounted over the image's. The container is on the host network, so the zenoh endpoint
# is the same on both sides.
set -euo pipefail

: "${ROBODOJO_IMAGE:?set ROBODOJO_IMAGE}" "${ROBODOJO_DIR:?set ROBODOJO_DIR}"
in=/workspace/RoboDojo
mkdir -p "${ROBODOJO_DIR}/eval_result"
cache=()
if [[ -n "${ROBODOJO_CACHE:-}" ]]; then
  mkdir -p "${ROBODOJO_CACHE}"/{cache,ov,nvidia-omniverse}
  cache=(
    -v "${ROBODOJO_CACHE}/cache:/root/.cache"
    -v "${ROBODOJO_CACHE}/ov:/root/.local/share/ov"
    -v "${ROBODOJO_CACHE}/nvidia-omniverse:/root/.nvidia-omniverse"
  )
fi
exec docker run --rm --init --gpus all --network host --ipc host \
  -e ROBODOJO_ENDPOINT -e ROBODOJO_PREFIX -e ROBODOJO_DIMOS_CAMERAS \
  -e VK_ICD_FILENAMES -e VK_DRIVER_FILES \
  -v "$(readlink -f "${ROBODOJO_DIR}/Assets"):${in}/Assets:ro" \
  -v "${ROBODOJO_DIR}/eval_result:${in}/eval_result" \
  -v "${ROBODOJO_DIR}/env_cfg:${in}/env_cfg" \
  -v "${ROBODOJO_DIR}/XPolicyLab/policy/dimos_agent:${in}/XPolicyLab/policy/dimos_agent" \
  "${cache[@]}" \
  "${ROBODOJO_IMAGE}" "$@"
