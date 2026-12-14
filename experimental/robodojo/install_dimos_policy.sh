#!/usr/bin/env bash
# Install the DimOS policy into a RoboDojo checkout and build the environments it runs in:
# dimOS's (the manipulation extra and the policy server's packages) and SAM 3's own.
#
#   experimental/robodojo/install_dimos_policy.sh <RoboDojo checkout>
#
# Idempotent. Run it from any directory; the dimOS checkout is the one this script is in.
set -euo pipefail

ROBODOJO_ROOT="$(cd "${1:?usage: install_dimos_policy.sh <RoboDojo checkout>}" && pwd)"
DIMOS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${DIMOS_ROOT}"

# dimOS with the manipulation extra, plus what XPolicyLab's policy server needs.
uv sync --no-default-groups --extra manipulation --inexact
VPY="${DIMOS_ROOT}/.venv/bin/python"
uv pip install --python "${VPY}" "msgpack-numpy>=0.4.8" h5py
SITE=$("${VPY}" -c "import site; print(site.getsitepackages()[0])")
echo "${ROBODOJO_ROOT}" > "${SITE}/robodojo_root.pth"

# SAM 3 in its own environment (newer transformers than dimOS pins).
"${VPY}" - <<'P'
import subprocess
from dimos.experimental.isolated_python.module import isolated_python_environment
from dimos.utils.data import get_project_root
project = get_project_root() / "native/python/sam3"
subprocess.run(["uv", "sync", "--project", str(project)], check=True, env=isolated_python_environment(project))
P

# The policy folder RoboDojo's eval client loads; the episode launcher and the eval client
# come unchanged from XPolicyLab's demo policy.
POLICY="${ROBODOJO_ROOT}/XPolicyLab/policy/DimOS"
mkdir -p "${POLICY}"
cp experimental/robodojo/policy/{deploy.py,deploy.yml,setup_eval_policy_server.sh} "${POLICY}/"
cp "${ROBODOJO_ROOT}/XPolicyLab/policy/demo_policy/"{eval.sh,setup_eval_env_client.sh} "${POLICY}/"
echo "${DIMOS_ROOT}" > "${POLICY}/dimos_root"
touch "${POLICY}/__init__.py"
"${VPY}" -c "import XPolicyLab, websockets, msgpack_numpy; print('dimos policy env ok')"
