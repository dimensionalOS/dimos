#!/usr/bin/env bash
# Run a RoboDojo command in RoboDojo's Docker image, for ROBODOJO_LAUNCHER.
#
#   ROBODOJO_LAUNCHER=/path/to/docker_launcher.sh
#   ROBODOJO_IMAGE   RoboDojo's image, with eclipse-zenoh and msgpack added
#   ROBODOJO_DIR     the RoboDojo checkout on this machine, with its Assets
#   ROBODOJO_CACHE   optional: a folder that keeps Isaac Sim's caches between runs
#   ROBODOJO_CONTAINER_RUNTIME   optional: podman (default docker)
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
# docker, or podman where there is no Docker daemon: they name the GPUs differently.
runtime="${ROBODOJO_CONTAINER_RUNTIME:-docker}"
gpus=(--gpus all)
if [[ "${runtime}" == podman ]]; then
  gpus=(--device nvidia.com/gpu=all)
fi
# The eval stops this script with a signal. The docker client does not always pass it on
# in time, and the container would run on: stop it by name.
name="robodojo-$$"
trap '"${runtime}" stop -t 10 "${name}" >/dev/null 2>&1' INT TERM
"${runtime}" run --rm --init "${gpus[@]}" --network host --shm-size 8g --name "${name}" \
  -e ROBODOJO_ENDPOINT -e ROBODOJO_PREFIX -e ROBODOJO_DIMOS_CAMERAS \
  -e VK_ICD_FILENAMES -e VK_DRIVER_FILES \
  -v "$(readlink -f "${ROBODOJO_DIR}/Assets"):${in}/Assets:ro" \
  -v "${ROBODOJO_DIR}/eval_result:${in}/eval_result" \
  -v "${ROBODOJO_DIR}/env_cfg:${in}/env_cfg" \
  -v "${ROBODOJO_DIR}/XPolicyLab/policy/dimos_agent:${in}/XPolicyLab/policy/dimos_agent" \
  "${cache[@]}" \
  "${ROBODOJO_IMAGE}" "$@" &
wait $!
status=$?
# A signal ends the first wait early: wait again for the container to be gone.
wait $! 2>/dev/null || true
exit "${status}"
