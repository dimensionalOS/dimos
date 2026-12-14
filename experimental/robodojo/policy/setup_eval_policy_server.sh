#!/bin/bash
# RoboDojo's policy-server launcher for the DimOS policy. XPolicyLab calls it with its demo
# policy's arguments; only the task, GPU, port and host are used. It runs one episode with
# experimental/robodojo/run_harness_episode.py in dimOS's own uv environment (not a conda env):
# the arx-x5-robodojo-harness blueprint, whose RoboDojo connection serves the benchmark's
# websocket, and an agent gateway holding one robot-use conversation (profile `robot-use`) per task.
#
# install_dimos_policy.sh copies this into XPolicyLab/policy/DimOS/ and records the dimOS
# checkout in dimos_root beside it. The environment it needs:
#   GOOGLE_APPLICATION_CREDENTIALS  a Vertex service-account file
#   SAM3SEGMENTATION__MODEL_PATH    the SAM 3 checkpoint (a folder or a Hugging Face id)
# and may set:
#   DIMOS_ROOT                      the dimOS checkout (default: the recorded one)
#   DIMOS_HARNESS_MODEL             the Vertex model id (default gemini-4-hydrogen)
#   DIMOS_HARNESS_TIMEOUT_MIN       when to stop everything (default 100)
#   DIMOS_ROBODOJO_LOG_ROOT         where episodes log (default: the checkout's logs/robodojo)
# Node 24 or 26 must be on PATH (`dimos agent` builds the gateway on first use).
set -euo pipefail

task_name=${2}
policy_gpu_id=${7}
policy_server_port=${9}
policy_server_host=${10:-"localhost"}

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
XPL_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
DIMOS_ROOT="${DIMOS_ROOT:-$(cat "${SCRIPT_DIR}/dimos_root")}"
LOG_ROOT="${DIMOS_ROBODOJO_LOG_ROOT:-${DIMOS_ROOT}/logs/robodojo}"

echo "[SERVER] task=${task_name}, port=${policy_server_port}, dimos=${DIMOS_ROOT}"
cd "${DIMOS_ROOT}"

mcp_port=$("${DIMOS_ROOT}/.venv/bin/python" -c \
    'import socket; s = socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1])')
# The gateway's Unix socket lives under the state directory: keep its path short.
state_dir="${LOG_ROOT}/gateway/${policy_server_port}"
if (( ${#state_dir} > 70 )); then state_dir="${TMPDIR:-/tmp}/dimos-harness-${policy_server_port}"; fi
exec env \
    PYTHONWARNINGS=ignore::UserWarning \
    CUDA_VISIBLE_DEVICES="${policy_gpu_id}" \
    "${DIMOS_ROOT}/.venv/bin/python" "${DIMOS_ROOT}/experimental/robodojo/run_harness_episode.py" \
        --mcp-port "${mcp_port}" --state-dir "${state_dir}" \
        --model "${DIMOS_HARNESS_MODEL:-gemini-4-hydrogen}" \
        --timeout-min "${DIMOS_HARNESS_TIMEOUT_MIN:-100}" \
        -- --viewer none --zenoh-domain "robodojo-${policy_server_port}" \
        run arx-x5-robodojo-harness \
        --robodojoconnection.port "${policy_server_port}" \
        --robodojoconnection.host "${policy_server_host}" \
        --robodojoconnection.xpolicylab-root "${XPL_ROOT}" \
        --robodojoconnection.log-root "${LOG_ROOT}"
