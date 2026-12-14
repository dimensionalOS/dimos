#!/usr/bin/env bash
# Requires the two measured commits in the local git object store.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(git -C "$HERE" rev-parse --show-toplevel)"
export R="$(mktemp -d "${TMPDIR:-/tmp}/sim2-compare.XXXXXX")"
export P="$R/pim" J="$R/jeff"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 PYTHONHASHSEED=0
: "${DIMOS_LCM:?Point DIMOS_LCM to the legacy dimos_lcm package directory from e63ced40}"
echo "Writing fresh results to $R"
mkdir -p "$P" "$J" "$R/messages"
ln -s "$(cd "$DIMOS_LCM" && pwd)" "$R/messages/dimos_lcm"
git -C "$REPO" archive 018ef87f6cd9503f529d05e1f83e3f4410e24d78 dimos pyproject.toml | tar -xf - -C "$P"
git -C "$REPO" archive 52e4d32a0255844078d8bb3eac2aa1e4a1e62f1c dimos pyproject.toml | tar -xf - -C "$J"
cp "$HERE"/demo_*.py "$R"
cp -R "$HERE/grid" "$R"
if [[ -n "${KITCHEN:-}" ]]; then
    for name in kitchen.mjb kitchen.json trajectory.npz; do
        cp "$KITCHEN/$name" "$R"
    done
fi
cd "$R"
python "$HERE/demo_fixtures.py"
python "$J/dimos/messages/generate_python.py" "$J/dimos/msgs/raw"
PYTHONPATH="$J" python - <<'PY'
from dimos.messages.generate_python import generate
from pathlib import Path
import os
for src in (Path(os.environ['J'])/'dimos/packages/sim2/messages',Path('grid').resolve()):
    generate(src,src)
PY
python demo_sweep.py
python demo_run_delivery.py
python demo_sweep.py --controls
python demo_run_delivery.py --controls
if [[ -f kitchen.mjb ]]; then
    SIDE=p PYTHONPATH="$P:$R/messages" python demo_complete.py
fi
PYTHONPATH="$J" python demo_gap.py
python demo_summary.py
