#!/bin/sh
# Usage: sh reconstruct.sh INPUT_DIR NEW_RUN_DIR [RECORDED_SWEEPS_DIR]
# Example recipe for the workbench recording only. Run from an installed dimos[real2sim].
set -eu
here=$(cd "$(dirname "$0")" && pwd)
inputs=$(cd "$1" && pwd)
if [ "$#" -eq 3 ]; then
    recording=$(cd "$3" && pwd)
fi
mkdir "$2"
cd "$2"

# No reference dimensions or poses are used in this build. The marker widths
# are independent observations. This scan already supplies metric scale.
if [ "$#" -eq 3 ]; then
    dimos real2sim prepare "$inputs/walk.mp4" "$recording/walk.db" survey \
        --calibration "$recording/rig.json" --hz 4 --exclude "$inputs/reserved.json"
else
    dimos real2sim prepare "$inputs/walk.mp4" "$inputs/lidar.npy" survey \
        --hz 4 --exclude "$inputs/reserved.json"
fi
python "$here/measure_bench.py" survey "$inputs/tags.json" dimensions.json

compare_views() {
    context=$1 scene=$2 output=$3 supports=$4
    shift 4
    dimos real2sim compare "$context/capture" "$context/photos.json" "$scene" "$output" \
        --lidar survey/points.npy --visibility 5 0.02 --tolerance-m 0.02 \
        --supports "$supports" "$@" > /dev/null
}

# These three deliberate faults exercise the same review tools as a real edit.
python "$here/author.py" dimensions.json survey draft --with-errors
compare_views survey draft/scene.usda before draft/supports.json
if dimos real2sim probe draft/scene.usda draft/passage.json draft/probe.json; then
    echo "The negative control passed despite a sealed opening." >&2
    exit 1
fi
python - <<'PY'
import json
from pathlib import Path

failure = json.loads(Path("draft/probe.json").read_bytes())
assert failure["status"] == "failed" and "/world/Tray/false_lid" in failure["pair"]
PY

# Author and fit only from the training images, then freeze one asset.
python "$here/author.py" dimensions.json survey forms
dimos real2sim bake survey/capture survey/photos.json forms/scene.usda forms/surfaces.json materials > /dev/null
python "$here/author.py" dimensions.json survey model --textures materials
dimos real2sim relight survey/capture survey/photos.json model/scene.usda model/lights.json model/fitted.usda > /dev/null
dimos real2sim pack model/fitted.usda workbench.usdz > delivery.json

# Vary mass and friction with a stronger USD layer. Keep this experiment separate.
mkdir experiment
dimos real2sim pack model/fitted.usda experiment/heavy.usdz --physics "$here/sensitivity.usda" > experiment/delivery.json
dimos real2sim probe experiment/heavy.usdz model/passage.json experiment/probe.json
python "$here/exercise.py" experiment/heavy.usdz experiment/exercise.json

# Everything below this line consumes the exact bytes that leave this folder.
dimos real2sim inspect survey inspection --scene workbench.usdz
compare_views survey workbench.usdz fit model/supports.json
dimos real2sim probe workbench.usdz model/passage.json probe.json
python "$here/exercise.py" workbench.usdz exercise.json
dimos real2sim check-views "$inputs/walk.mp4" survey reserved > /dev/null
compare_views reserved workbench.usdz review model/supports.json --check
printf '%s\n' "Open inspection/index.html, before/index.html, fit/index.html and review/index.html."
