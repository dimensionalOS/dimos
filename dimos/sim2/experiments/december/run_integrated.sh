#!/usr/bin/env bash
# Run in the dependency environment of the pinned Sim2 stack, with Git objects available.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
repo="$(git -C "$here" rev-parse --show-toplevel)"
revision=210e0b7a767fa1ad0a36b67b63ef5e72f0a48b27
export R="$(mktemp -d "${TMPDIR:-/tmp}/sim2-integrated.XXXXXX")"
export P="$R/source" SIDE=p
export PYTHONPATH="$P" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1
echo "Writing fresh results to $R" >&2
mkdir -p "$P"
git -C "$repo" archive "$revision" dimos pyproject.toml | tar -xf - -C "$P"
if [[ -n "${KITCHEN:-}" ]]; then
    for name in kitchen.mjb kitchen.json trajectory.npz; do
        ln -s "$(cd "$KITCHEN" && pwd)/$name" "$R/$name"
    done
fi
cd "$R"
python "$here/demo_fixtures.py"
python "$P/dimos/messages/generate_python.py" "$P/dimos/msgs/raw"
python "$here/demo_integrated.py" | tee "$R/integrated.jsonl"
