# From phone video to a metric survey

A single-lens walkthrough gives relative camera poses. Supply a known distance
for scale and a level surface for orientation. Choose **one** of the two
calibrations below on a real job. The example runs both on the same generated
clip so you can compare them.

Use the [installed Real2Sim tools](/packages/dimos-real2sim/docs/usage/real2sim.md#install)
in an empty directory. No LiDAR, Blender, robot or external downloads are needed.

## Register the fit images

```sh
python - <<'PY'
from pathlib import Path
from dimos.real2sim.survey.demo_tagged import fixture

fixture(Path("inputs"), Path("truth.json"), seed=62015)
PY
printf '[[4,4],[9,10],[15,15]]\n' > reserved.json
dimos real2sim register inputs/walk.mp4 fit --hz 4 --max-size 0 --exclude reserved.json
```

This leaves four of the 20 frames out of the camera solve. For a real walk,
use a fixed lens, move sideways and keep the same features visible from
different heights. Choose your own inclusive decoded frame ranges **before**
registration. Retain the entire `fit/` directory, including the feature
database and sparse model.

Inspect `fit/fit-review.json` against the fit images. Look at unusually large
steps, elapsed time, shared tracks and optical depth together. Positions are
still in reconstruction units. A low overall reprojection error can hide
a misplaced camera. Record confirmed exclusions in the
[survey calibration](/packages/dimos-real2sim/docs/usage/real2sim.md#review-the-fit).

When the fit has weak overlap through a turn, re-register in a new directory.
Keep the original `--hz` and `--exclude`. Add `--refine turns.json --subdivisions 2`
where `turns.json` holds inclusive frame ranges in the same format as the
exclusions. This keeps every original fit selection and adds sharp frames
inside the requested ranges. Exclusions take precedence. Check the resulting
track support before accepting the new map.

## Option A. Use the width of a level marker

```sh
dimos real2sim prepare-video fit tags --anchors inputs/anchors.json
```

The generated `anchors.json` uses AprilTag 1 as the origin. Its 140 mm outer
square sets scale. X points right on the print, Y toward the top and Z out of
the page. Inspect `alignment.check_error_m` in `tags/survey.json`. This is
the measured width of tag 2 minus its declared width. Tag 2 never sets scale.
The standalone `calibrate` command writes just the camera set. Use
`prepare-video` to include the frozen survey needed by `check-views`.

## Option B. Use measured distances between landmarks

Here the floor marker centres set scale. A second pair on the lip checks it.
The top left corner of marker 1 supplies a third point on the floor. The four
pixel observations below refer to this generated clip at its original size.

```sh
python - <<'PY'
import json
from pathlib import Path
from dimos.real2sim.survey.landmarks import MetricLength, measure
from dimos.real2sim.survey.video import marker_review

fit = Path("fit")
review = marker_review(
    fit, {1: "left", 2: "right", 4: "rim_a", 5: "rim_b"},
    family="DICT_APRILTAG_36h11",
    references=(MetricLength(start="left", end="right", length_m=1.05, source="fixture"),),
    checks=(MetricLength(start="rim_a", end="rim_b", length_m=0.42689, source="fixture"),),
    check_views=("frame_00000008.jpg",),
)
draft = review.model_dump(mode="json")
draft["observations"]["back"] = {
    "frame_00000001.jpg": [455.9, 703.6],
    "frame_00000006.jpg": [329.9, 626.1],
    "frame_00000012.jpg": [300.5, 470.0],
    "frame_00000018.jpg": [357.2, 356.7],
}
(fit / "review.json").write_text(json.dumps(draft, indent=2))
measurement = measure(fit)
print(measurement.check_errors_m, measurement.image_errors_px)
PY
printf '{"world":{"origin":"left","x":"right","xy":"back"}}\n' > site.json
dimos real2sim prepare-video fit survey --calibration site.json
```

For an unmarked site, create `fit/review.json` using the same
[`Review` fields](/packages/dimos-real2sim/python/dimos/real2sim/survey/landmarks.py).
Set `camera_sha256` to the digest of `fit/cameras.json`. For each physical
corner in `observations`, supply its column and row in at least three
separated fit images. The top left pixel centre is (0.5, 0.5). Inspect
correspondences before accepting them. Supply your measured `references`
and keep independent lengths in `checks`. Use three non-collinear points on
a level surface for `world`. Looking down, the direction from `origin` to
`x` defines +X and `xy` lies on the +Y side.

Frame 8 participated in camera registration but its marker centres only
check the landmark fit. The `measure` result gives lengths in metres in
the original orientation. `prepare-video` writes world coordinates under
`alignment.landmarks_m` in `survey/survey.json`.

## Check the excluded frames

On a real job freeze the authored scene before using the reserved views.
The example checks camera placement alone.

```sh
dimos real2sim check-views inputs/walk.mp4 survey heldout --capture fit
```

Use `tags` instead of `survey` for option A. Read `heldout/registration.json`
for requested and placed counts and each failure reason. All four reserved
frames should register in this example. For a final image comparison, use
`heldout/capture` and `heldout/photos.json` with `compare --check`.
Report coverage alongside the image errors.
