#!/bin/sh
# Usage: sh reconstruct.sh INPUT_DIR NEW_RUN_DIR [RECORDED_SWEEPS_DIR]
# Or:    sh reconstruct.sh INPUT_DIR PREPARED_RUN_DIR --capture CAPTURE_DIR
# Workbench example only. Run from an installed uv sync --only-group real2sim --python 3.12.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
inputs=$(cd "$1" && pwd)

# The marker widths stay independent. The scan supplies metric scale.
if [ "${3-}" = "--capture" ]; then
    # The caller already prepared $2/survey against this registration.
    capture=$(cd "$4" && pwd)
else
    mkdir "$2"
    capture=survey/capture
    if [ "$#" -eq 3 ]; then
        dimos real2sim prepare "$inputs/walk.mp4" "$3/walk.db" "$2/survey" \
            --calibration "$3/rig.json" --hz 4 --exclude "$inputs/reserved.json"
    else
        dimos real2sim prepare "$inputs/walk.mp4" "$inputs/lidar.npy" "$2/survey" \
            --hz 4 --exclude "$inputs/reserved.json"
    fi
fi
cd "$2"
python "$here/measure_bench.py" survey "$inputs/tags.json" dimensions.json --capture "$capture"

compare_views() {
    images=$1 context=$2 scene=$3 output=$4 supports=$5
    shift 5
    dimos real2sim compare "$images" "$context/photos.json" "$scene" "$output" \
        --lidar survey/points.npy --visibility 5 0.02 --tolerance-m 0.02 \
        --supports "$supports" "$@" > /dev/null
}

# These three deliberate faults exercise the same review tools as a real edit.
python "$here/author.py" dimensions.json survey draft --with-errors
compare_views "$capture" survey draft/scene.usda before draft/supports.json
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
dimos real2sim bake "$capture" survey/photos.json forms/scene.usda forms/surfaces.json materials > /dev/null
python "$here/author.py" dimensions.json survey model --textures materials
dimos real2sim relight "$capture" survey/photos.json model/scene.usda model/lights.json model/fitted.usda > /dev/null
dimos real2sim pack model/fitted.usda workbench.usdz > delivery.json

# Vary mass and friction with a stronger USD layer. Keep this experiment separate.
mkdir experiment
dimos real2sim pack model/fitted.usda experiment/heavy.usdz --physics "$here/sensitivity.usda" > experiment/delivery.json
dimos real2sim probe experiment/heavy.usdz model/passage.json experiment/probe.json
python "$here/exercise.py" experiment/heavy.usdz experiment/exercise.json

# Everything below this line consumes the exact bytes that leave this folder.
dimos real2sim inspect survey inspection --scene workbench.usdz --capture "$capture"
compare_views "$capture" survey workbench.usdz fit model/supports.json
dimos real2sim probe workbench.usdz model/passage.json probe.json
python "$here/exercise.py" workbench.usdz exercise.json
dimos real2sim check-views "$inputs/walk.mp4" survey reserved --capture "$capture" > /dev/null
compare_views reserved/capture reserved workbench.usdz review model/supports.json --check
printf '%s\n' "Open inspection/index.html, before/index.html, fit/index.html and review/index.html."
