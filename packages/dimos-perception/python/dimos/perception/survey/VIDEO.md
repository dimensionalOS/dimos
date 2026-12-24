# Measuring a local task from video

This is an offline authoring workflow. A standard single-lens walkaround
gives relative shape. It needs one independently known metric distance.
Keep private clips and recovered scenes outside version control.

For unmarked room proposals, multi-view refinement and a Sim2 scene,
see [the phone walkthrough workflow](/packages/dimos-simulation/docs/usage/real2sim.md).
The tabletop workflow below uses the same camera and landmark formats.

## Record the space

Use a normal 1× lens, good light and a still workspace. Move sideways in an
arc, keeping overlapping views of the work surface, objects, approach
aisle and floor contacts. See the same features from both sides. A pan
from one spot gives poor depth. Avoid zoom, lens switches and digital
stabilization that changes the field of view. Leave a ruler or tape along a
long edge and include its ends. A known tabletop width can work too.
A second independent dimension lets you check the scale. Measure it
separately. A long rigid edge is preferable to a short or flexible handle.
Include the floor beside at least two legs. Aim to see a single corner of
each foot from multiple viewpoints. The nearest point moves as you walk.

## Recover camera views

```sh
uv sync --package dimos-perception --extra scene-video --inexact --locked
```

```python
from pathlib import Path
from dimos.perception.survey.video import extract_views, reconstruct, sha256

folder = Path("review")
clip = extract_views(Path("walkthrough.mov"), folder)
solution = reconstruct(folder)
print(sha256(folder / "cameras.json"))
print(sorted(solution.views))
```

Use a new folder for a new attempt. The frame index, presentation time,
rotation, sharpness and image hash are retained in `clip.json`. The unscaled
sparse model and database can be opened in COLMAP. Camera positions and
orientations correspond to the extracted images. The camera convention
is X right, Y down, Z forward. The model uses a shared SIMPLE_RADIAL lens.
See [COLMAP capture and reconstruction](https://colmap.github.io/tutorial.html)
and [Schönberger and Frahm](https://www.cv-foundation.org/openaccess/content_cvpr_2016/html/Schonberger_Structure-From-Motion_Revisited_CVPR_2016_paper.html).

## Review scale and geometry

### Optional marker pass

If you can prepare the stationary workspace, mark the points with removable
ArUco 4×4 markers from the 50-ID dictionary. Centre each marker on the
physical feature to measure. A card on an edge can overhang the surface.
Keep the centres in the same planes as the surfaces and measure the
centre-to-centre distances independently. Use ordinary image annotations
below for points that cannot be marked accurately. Record one walkaround
before moving anything and reserve several registered views for checking.
Remove the survey cards before calibrating the fixed RGB-D camera.

The G1 survey sheets assign IDs 20 through 34 to the table, tote rim,
floor, destination and landing in that order. The lookup is explicit
so another installation can use other IDs. Choose actual image names
and replace the example dimensions with measured lengths.

```python
from dimos.perception.survey.landmarks import MetricLength
from dimos.perception.survey.tabletop import DELIVERY, FLOOR, RIM, TABLE
from dimos.perception.survey.video import marker_review

markers = dict(enumerate((*TABLE, *RIM, *FLOOR, *DELIVERY), start=20))
draft = marker_review(
    folder,
    markers,
    references=(
        MetricLength(start="near_left", end="far_left", length_m=1.430, source="tape"),
    ),
    checks=(
        MetricLength(start="near_left", end="near_right", length_m=0.740, source="tape"),
        MetricLength(start="delivery_a", end="delivery_b", length_m=1.230, source="tape"),
    ),
    check_views=("frame_00000021.jpg", "frame_00000067.jpg", "frame_00000098.jpg"),
)
(folder / "draft.json").write_text(draft.model_dump_json(indent=2))
```

Inspect the correspondences in the source images, correct any mistakes
and save the approved file as `review.json`. Continue with `measure` below.
The detector intersects marker diagonals after correcting for the camera
lens. It checks every image hash, excludes reserved views from the fit
and rejects ambiguous IDs. The printed size provides no metric scale.
If a card cannot be placed on the intended point, annotate that feature
by hand and keep the held-out images out of its fit.

### Manual pass

Use pixel coordinates (column, row) from the extracted JPEGs. Give each
distinctive physical corner one label across at least three registered
views. Favor five or more well-separated angles. Skip occluded corners.
When clicking in a JPEG, the top left pixel centre is at (0.5, 0.5) in
[COLMAP coordinates](https://colmap.github.io/database.html#keypoints-and-descriptors).

To inspect a candidate feature in additional views, mark two well-spaced
views first. Replace the image names and pixels here with actual selections.

```python
import cv2
from dimos.perception.survey.video import review_sheet

anchors = {
    "rule_start": {"frame_00000003.jpg": (451, 320), "frame_00000103.jpg": (430, 335)},
    "rule_end": {"frame_00000003.jpg": (725, 322), "frame_00000103.jpg": (601, 263)},
}
patches = review_sheet(folder, anchors, ["frame_00000047.jpg", "frame_00000084.jpg"])
cv2.imwrite(str(folder / "check.png"), patches)
```

The margins show the original image coordinates. Small ticks are two pixels
apart. The grid centres are rounded to multiples of ten. Inspect the feature
and enter a new observation manually. A crop can show a different object,
an occlusion or a blur. The two anchor clicks alone never qualify a point.

Put the reviewed correspondences and reference lengths in `review.json`
alongside `cameras.json`. Illustrative data follows.

```json
{
  "camera_sha256": "<digest printed above>",
  "observations": {
    "rule_start": {"frame_00000003.jpg": [451, 320], "frame_00000047.jpg": [228, 407], "frame_00000103.jpg": [430, 335]},
    "rule_end": {"frame_00000003.jpg": [725, 322], "frame_00000047.jpg": [442, 511], "frame_00000103.jpg": [601, 263]}
  },
  "references": [
    {"start": "rule_start", "end": "rule_end", "length_m": 1.0, "source": "Tape from 0 to 100 cm"}
  ]
}
```

```python
from dimos.perception.survey.landmarks import measure

survey = measure(folder)
(folder / "survey.json").write_text(survey.model_dump_json(indent=2))
```

When you have another measurement, add a `checks` array to `review.json`
using the same fields as `references`. Use a different pair of observed
landmarks. Prefer endpoints independent of the scale reference. The
solver uses only `references` to fit scale. A check differing by more
than 3% stops the fit. `survey.check_errors_m` gives the reconstructed
distance minus the measured length in order. An empty list means scale
has no external check. An erroneous scale can still pass a single-ruler fit.

The first checks require a connected reconstruction covering at least
three quarters of the selected frames with sufficient structure. Each
point needs parallax, positive depth and at most 4 px reprojection error.
Review the named view on a failure. The reported sensitivity is the
maximum displacement when one selected view is left out. It measures
internal agreement. A wrong reference, a warped map or lens changes can
still produce biased estimates. The scale reference cannot double as an
independent test of the result. Inspect the remaining lengths.

Reserve two or three well-separated registered frames before clicking any
points. To test the fitted positions on other images, use `review_sheet`
with the original observations and these unused filenames. Read the rulers
immediately above and to the **left of the same tile**. Enter only clearly
visible points. Add a field like this one to the review, replacing the
example coordinates with measured pixels.

```json
{
  "image_checks": {
    "frame_00000084.jpg": {"rule_start": [442.5, 510.5], "rule_end": [811.5, 513.5]}
  }
}
```

Run `measure` again. The fit ignores these clicks. The check rejects frames
used by any landmark, unregistered or invisible points and errors over
4 pixels. Inspect `survey.image_errors_px` for each checked mark. A rejected
check is evidence to inspect the images and assumptions. Record any second
attempt separately. These checks share the camera solution and clip.
They cannot independently establish metric scale or detect all lens bias.
A survey with no image checks has no evidence from unused views.

Metric positions still have arbitrary orientation and origin. Each
scene author is responsible for defining its own axes, checking required
geometry and choosing explicit collision and material assumptions.
Only the prepared scene goes into a simulation. This procedure does not
estimate object mass, friction or robot dynamics.

## Tabletop rehearsal

Name the four corners of a level work surface `near_left`, `near_right`,
`far_right`, `far_left`, in that order while facing the table. Mark the
outer upper corners of the tote rim `rim_a` to `rim_d` in the same order,
and two separate table contacts with the floor as `foot_left` and
`foot_right`. Reconstruct these points alongside the scale endpoints.
The long axis of this tote faces the operator. Supply only a range that
you actually inspected for the whole swept tote and grippers.

```python
from dimos.perception.survey.tabletop import fit_table

layout = fit_table(
    folder / "survey.json",
    clear_interval_m=(-0.15, 0.06),
    review="Checked the front aisle, swept volume and support. Small proxy appropriate.",
)
(folder / "fixture.json").write_text(layout.model_dump_json(indent=2))
```

X points out of the near edge and Y to the right as seen by the operator.
The interval is the lateral range of allowed object **centres** relative
to the pickup. A line review leaves depth fixed. If you have checked a
whole rectangle, also pass `clear_depth_m=(-0.05, 0.05)` for up to 5 cm
toward the back and 5 cm toward the operator. Inspect the complete sweep
including fingers, neighbouring objects and clearance in that volume.
All numbers here are examples for the synthetic kitchen.

For a transfer between two surfaces, also mark the four corners of the
destination and the landing centre. See [binding a reconstructed
workspace](/docs/usage/g1-workspace.md#bind-a-reconstructed-workspace)
for the point names, semantic roles and the registration procedure.

When preparing a new evaluation, derive the target from that same survey.

```python
target = layout.destination(right_m=-0.145)
# Put layout.model_dump(mode="json", exclude_none=True) and target in the
# new table_fixture and destination_position fields of the task protocol.
```

This keeps the goal on the measured support. A destination outside the
reviewed area or from a different table height fails validation. A valid
surface point can still be beyond the robot's reach.

The loader translates the task to the existing simulation
coordinates. It uses the estimated table dimensions, relative pickup and
yaw. The stock template uses 300 × 200 × 150 mm and 0.85 kg. For another
rigid tote with 15 mm rims, provide its independently measured outside
length, width and height as `tote_m` in metres in `fit_table`. The crossing
experiment uses those dimensions for the hollow shell, inertia and wrist
spacing. Measure the mass and friction separately. The floor, leg shapes
and surface thickness are approximations. The fit rejects mismatched
sizes, excess sensitivity or a placement beyond the support.
Qualify reach and loaded gait separately.

Use the existing kitchen scene with the `tote_approach`
spawn and `--kitchenliving.table-fixture=/absolute/path/to/fixture.json`.
This replaces the rest of the apartment with the local proxy. Keep the
original capture, sparse model, annotation and review together. The proxy
is suitable for local simulation experiments only.
### Preserve nearby clutter

Review the complete approach, arm clearance and both ends of a move.
The local proxy omits unmarked objects. For a fixed exclusion, mark
one **top centre** as an additional point in the same survey, such as
`mug`. Check it on unused images too. Supply the full conservative
extent in metres along table X, table Y and up. Include handle reach on
both sides of the centre, scale uncertainty and things the camera misses.
If the object moves or the bounds are uncertain, clear or resurvey the
area before rehearsal.

```python
layout = fit_table(
    folder / "survey.json",
    clear_interval_m=(-0.15, 0.06),
    clear_depth_m=(-0.05, 0.05),
    obstacles_m={"mug": (0.19, 0.12, 0.12)},
    review="Synthetic mug rim checked from both sides. Envelope includes handle.",
)
(folder / "fixture.json").write_text(layout.model_dump_json(indent=2))
```

The box sits on the surface at the measured centre. It has static
collision and matching visible geometry. A box cannot reproduce the
contact response of a loose object. Desktop and the evaluator reject
short transfers whose swept tote and gripper bounds overlap the box.
The evaluator checks both nominal and settled starting positions. This
conservative rectangle can exclude a spot reachable along another path.
It says nothing about arm or whole-body clearance. Inspect the work area
again after any change. An empty obstacle list preserves the original
fixture encoding.

### See the proxy against an unused image

When you have `image_checks`, run this after fitting the fixture. The
review needs the same camera file, marked points, selected JPEGs and
survey used by the fixture. A changed source or a frame already used
to fit a point cannot provide a confirmation.

```python
from dimos.perception.survey.video import review_table

for image in survey.image_errors_px:
    annotated = review_table(folder, image, layout)
    output = folder / ("inspect-" + Path(image).stem + ".png")
    if not cv2.imwrite(str(output), annotated):
        raise OSError(output)
```

Look at the fit from both ends of the table. Cyan traces the support,
blue traces the **simulated** rim using the fixed proxy dimensions,
and amber traces the approved range of tote centres at tabletop
height. A line is expected if the review omitted depth. The overlay
has no occlusion model. The amber mark does not include grippers or
the outside of the tote. Red boxes mark the reviewed exclusions. Check
that each one encloses the object in every unused view. Exclude any
unmodelled obstruction from the work area before rehearsal. Keep all
source images and overlays local.

### Check the geometry before using it

Reserve whole camera views before marking fit pixels. Pick a pixel
tolerance before evaluating. The acceptance test projects the actual task
proxy through the recovered camera and requires independent evidence for
every required corner. Keep the original files so a reviewer can see the
same pixels.

```python
from dimos.perception.survey.video import verify_fixture

errors_by_view = verify_fixture(folder, layout, max_error_px=pixel_limit)
```

For a second, depth-equipped capture, choose a calibration and a pose at
exposure time. Register each view independently. Two recordings of a
stationary desk do not need a shared clock. They do need the same metric
frame. Do not match a moving actor across asynchronous passes.

```python
from dimos.perception.survey.depth import compare_depth, support_depth

table = layout.surface
rendered = support_depth(
    lens, world_from_optical, x_m=table.x, y_m=table.y, height_m=table.height
)
report = compare_depth(
    measured_axial_m, rendered, reserved_mask, tolerance_m=distance_limit
)
```

Use `CameraIntrinsics.from_info` for the matching depth camera. Supply
`world_from_optical` as a `Registration` in the work surface frame and
correct any measured depth bias once on the observation side. Depth is
optical Z in metres. Positive residuals mean something was closer than
the rendered model. The isolated support renderer is useful on a clear
patch. A tote, arm or table edge can occlude the surface. Keep an
unmasked result for inspection. Specify the clear patch independently
of the measured errors. For a complete scene pass the full renderer
depth on identical rays to the same comparison. Inspect missing coverage,
signed bias and tail errors separately. One low median does not establish
clearance at the rim.

This uses the per-view comparison from [AHa-3D](https://kevinxu02.github.io/real2sim-indoor-site/aha3d/)
as a review method. Geometry and instance labels are still reviewed by
the operator. Continue with [the paired walk](../../../docs/usage/g1-workspace.md#register-a-separate-walk).
