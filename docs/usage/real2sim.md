# Reconstruct a workspace from a phone walkthrough

Use this offline prototype to recover visible rectangular surfaces, inspect
the fit and prepare a Sim2 scene for a transfer between two fixed worktops.
An engineer and the DimOS agent use the same local files and commands.
A captured robot walk, depth sensor, hosted model and network service are
unnecessary. Keep the original media and generated files outside Git.

## Start with a tagged recording or an existing USD

Install the `real2sim` extra on Python 3.12. The `sim` extra alone is
sufficient to load the prepared scene. `dimos real2sim guide` reads the
same packaged instructions used by the agent. These are batch operations.
They run without starting a robot, an MCP server or an inference service.

Reserve evaluation intervals before extracting frames. For example, put
`[[21,36],[200,215]]` in `blocked.json` to exclude those inclusive,
zero-based ranges. Keep the original video and grading data separate
from the author's working directory. Use one horizontal marker to set the
scale and a second one as a check. Specify widths in metres across the
outer black square. In `anchors.json` write e.g.

```json
{"family":"DICT_APRILTAG_36h11","reference":1,"width_m":0.1,"verify":2,"verify_width_m":0.1}
```

```sh
dimos real2sim register walk.mp4 fit --hz 3 --exclude blocked.json --revisits 6
dimos real2sim calibrate fit anchors.json photos.json
```

The corresponding Python operations are

```python
from pathlib import Path
from dimos.perception.survey.calibration import Anchors, calibrate
from dimos.perception.survey.video import extract_views, reconstruct

folder = Path("python-fit")
extract_views(Path("walk.mp4"), folder, exclude=((21, 36), (200, 215)))
solution = reconstruct(folder, revisits=6)
anchors = Anchors.model_validate_json(Path("anchors.json").read_bytes())
photos = calibrate(folder, anchors)
assert photos.frame is not None
print(len(solution.views), solution.rms_point_error_px, photos.frame.check_error_m)
Path("python-photos.json").write_text(photos.model_dump_json(indent=2))
```

Review every side and rejected detection in `frame.markers`. The origin
is the reference centre. X points right along the top of the printed
code, Y toward the top and Z out of the paper. Estimate the floor and
transform the scene and all optical frames together. Every registered
frame in this calibration is for fitting. Do not report those images as
unseen evidence.

For incomplete registration run `dimos real2sim recover fit retry`. This
copies the feature database and matches across disconnected parts of the
walk. Calibrate the new directory to a new output file. Compare coverage,
parallax and individual marker residuals. Even a low overall RMS can hide
a poor solution at one desk. A new camera solution invalidates calibration.

Create or edit ordinary Z-up, metre-scale USD. Keep a single dynamic root
for each movable item. Give a container separate floor and wall colliders.
Test a candidate independent of its author. Put e.g. the following in
`path.json`, using your own scene's paths and world coordinates.

```json
{"subject":"/world/item","support":"/world/bin/base","waypoints":[[0,0,0.3],[0,0,0.08]]}
```

`dimos real2sim probe scene.usda path.json trial.json` calls
`dimos.simulation.scenes.passage.probe_file`. The positions describe the
body origin, holding the initial orientation. The probe checks sampled
clearance against imported collision geometry and releases from the last
position. Inspect the nearest pair, support contacts, motion and status.
A blocked or inconclusive result exits nonzero. Keep the failure, fix the
scene, and run the same path again. A successful passage is specific to
the path, sampling distance, uncertainty budget and assumed physics.
It does not establish graspability, real mass or a feasible robot trajectory.

For a reproducible synthetic walkthrough, call
`dimos.perception.survey.demo_tagged.fixture(Path("inputs"), Path("truth.json"), seed=42)`.
Keep the seed and truth outside the author's environment. Only expose
`inputs` and your task. Additional markers 3, 4 and 5 provide the support
and rim observations. Compare the final imported body poses and dimensions
against truth separately. For unmarked rooms use the review process below.

## Recover and refine the draft

Use the locked environment on Python 3.12. Choose fresh paths for each
attempt so failed fits and previous results stay inspectable.

```sh
uv sync --locked --extra real2sim --python 3.12
source .venv/bin/activate
dimos real2sim draft walk.mov capture
dimos real2sim refine capture capture/suggestions.json iteration-1
```

Record a static walkthrough with lateral motion and overlapping views.
The camera solver assumes a single lens and one radial distortion model.
Inspect registration, floor coverage and lens changes. Weak texture,
rolling shutter, zoom, moving people, a pan or steps between floors can
invalidate the fit. Do not rely on floor height until the floor patch has
been identified in the images.

* `clip.json` contains the video digest and original presentation times.
  `cameras.json` indexes the connected sparse model. The solver requires
  at least eight selected frames, six registered views, 75% registration,
  100 points and RMS reprojection error at most two pixels.
* `initial.json` records planar patches detected from multi-view tracks.
  `draft.json` corrects horizontal edge orientation and extent using
  repeated RGB transitions. The level frame has an estimated ground plane,
  X approximately camera-right and Z up. Its units are arbitrary.
  An upright wall or cabinet face is a vertical candidate.
* Compare `overlays/` with the extracted images. The yellow and cyan
  wireframes show horizontal and vertical patches, including hidden edges.
  The low and high extents only describe observed evidence. Occlusion can
  merge two objects or split one. Check what the task actually touches.
* Edit a copy of `suggestions.json`. Each label maps an image filename to
  [x,y] in the extracted image, with the first pixel centre at [0.5,0.5].
  A top has four counterclockwise labels starting at its local (−X,−Y)
  corner, such as `bench_0` through `bench_3`. Require three or more
  nondegenerate views of each corner, spanning at least eight degrees.
  Remove mismatches and add missed tops. Keep check images separate.
* Repeat `refine` to a new directory. Inspect `fit.json` for rejected tracks,
  maximum pixel errors before and after the joint rectangular fit, and the
  updated geometry. Inspect the new overlays. An optimizer can trade a worse
  maximum error for better overall agreement. Keep that distinction visible.
  Shape and identity decisions still require review by an agent or engineer.

The three reserved frames participate in camera recovery. Their independent
corner annotations are excluded from edge fitting and refinement. These
are checks of geometry conditional on that camera solution. Correlated
camera errors require a different measurement. Once used for tuning, a
check becomes development evidence. Use fresh evidence for acceptance.

## Bind a measured workspace

Without a known distance keep the relative draft. Never invent a physical
length from the apparent size of a familiar object. Fill out the accepted
training observations in `capture/review.json` using the existing
[landmark format](/dimos/perception/survey/VIDEO.md). Add the following.

1. Supply a measured distance in `references` and a separate withheld
   distance in `checks`. Each record contains `start`, `end`, `length_m`
   and `source`. Use different endpoint pairs.
2. Mark visible corners on the unannotated reserved photographs. In
   `image_checks`, map each frame name to a dictionary of labels and
   [x,y] clicks. Cover every task corner at least once. Never copy a
   projection into the checks.
3. Create a separate `plan.json`. Use SHA-256 of the exact draft and review
   files. This example illustrates the field names. Replace the illustrative
   dimensions, route, evidence and assumptions with the actual review.

```json
{
  "draft_sha256": "<digest of capture/draft.json>",
  "review_sha256": "<digest of capture/review.json>",
  "roles": {
    "source": "bench", "source_name": "Packing bench",
    "destination": "dispatch", "item": "parcel", "item_name": "Parcel"
  },
  "entities": {
    "bench": {"patch": "patch_04", "corners": ["bench_0","bench_1","bench_2","bench_3"]},
    "dispatch": {"corners": ["desk_0","desk_1","desk_2","desk_3"]},
    "parcel": {"support": "bench", "mass_kg": 0.6,
               "corners": ["parcel_0","parcel_1","parcel_2","parcel_3"]},
    "back": {"patch": "patch_01", "wall_thickness_m": 0.08}
  },
  "approach_xy_m": [[-1.2,-0.33],[1.1,-0.33]],
  "envelope_m": [0.4,0.46,1.35],
  "uncertainty_m": 0.012,
  "assumptions": "Reviewed strip with solid plinths. Assumed mass, thickness and default friction.",
  "omissions": ["Occluded surfaces and space beyond the visible floor."]
}
```

Include relevant fixed obstacles. Walls use centred thickness. Horizontal
tops become solid boxes extending down to their support. Review full swept
width, carried load, turn and height. The approach starts at the first
waypoint with a floor-level spawn frame. The clearance check uses a
circumscribed cylinder along the entire polyline and reserves twice the
declared boundary uncertainty. The destination check assumes a centred
landing at unchanged yaw. This model cannot establish legroom under a
table, clearance inside a tote rim, deformability, grip, mass or friction.

```sh
dimos real2sim export capture plan.json world
dimos real2sim verify world "$REVISION"
```

Keep the revision printed by export with the trial inputs. `room.json`
contains the fit, uncertainties, provenance and corner residuals. The
paired JPEGs compare a reserved image overlay with a ray cast through the
recovered lens into Sim2's compiled geometry. Black indicates a missed ray.
The right-hand image uses diagnostic colours. `report.json` binds the USD,
measurement and map by digest. Inspect support, obstacle and approach
margins and the simulated motion after one second of gravity. The five
landing probes place the item 10 mm above the centre and four shifted
positions. These test support and collider stability only.

## Use the frozen scene

```python
from pathlib import Path
from dimos.simulation.scenes.surveyed_room import SurveyedRoom, load_room

config = load_room(Path("world"), revision)
scene = SurveyedRoom.blueprint(usd=config.usd)
mount = SurveyedRoom.mounts.main
```

Compose the ordinary simulated hardware on that mount. Its full model
must fit the guide volume. `occupancy.lcm` is a DimOS `OccupancyGrid`
in the scene's world frame. Static obstacles are occupied, the reviewed
approach strip is free and the remaining space is unknown. Moving parcels
are excluded from the static map. A G1 Point-LIO premap and an observation
provider are separate inputs to [workspace execution](/docs/usage/g1-workspace.md).
Keep initial poses and evaluator-only data out of the action provider.
Freeze the scene before comparing programs. An edited scene needs a new
review and revision.

## Reproduce an unmarked fixture

Use an empty output root. Run the same commands with `b`, `c` and `d` for other
layouts. The generator alone owns the true camera poses and object sizes.
The annotation step supplies scale, a check length, assumed physics and
withheld visible corner pixels. All fitted corner tracks come from RGB.

```sh
root=$(mktemp -d)
site=a
python -m dimos.perception.survey.demo_walkthrough "$root" render --layout "$site"
p="$root/$site"
dimos real2sim draft "$p/walk.mp4" "$p/survey" --hz 4
dimos real2sim refine "$p/survey" "$p/survey/suggestions.json" "$p/refined"
python -m dimos.perception.survey.demo_walkthrough "$root" annotate --layout "$site"
dimos real2sim export "$p/survey" "$p/plan.json" "$p/world"
```

These deliberately textured scenes have a single upright camera, a ground
plane, a wall, two rectangular plinths and a box. The fixture binds the
highest top to its nearest support. Real site identities require review.
A failed attempt can be diagnosed from the retained tracks and the
development overlays. Preserve its result when testing a correction.

## Check an assembled G1 in simulation

Install the additional G1 dependencies in the locked environment. Pass the
revision printed by export. Only the simulator parts of the G1 blueprint
are instantiated. This check needs the standard local G1 assets.

```sh
uv sync --locked --extra scene-video --extra g1-holosoma --python 3.12
dimos real2sim verify world "$REVISION" --g1
```

The check compares the simulated pelvis with the reviewed start and the
bounds of every attached geometry with the declared volume. The reported
bounds are relative to the spawn floor frame. A body can fit while its
hands extend beyond the volume. Revisit the approach if clearance fails.
A static fit leaves balance, reach, controller behavior, grasp, camera
delivery and localization untested.

## Fixture evidence

On macOS with Python 3.12 the four walkthroughs yielded these maximum
errors. Length uses the independent segment. Corners compare projected
geometry with separate pixel labels. Size compares each of the nine box
dimensions with the generator after export.

| Layout | Registered frames | Length | Corner | Size |
| --- | ---: | ---: | ---: | ---: |
| A | 26/26 | 1.884 mm | 1.311 px | 2.50 mm |
| B | 26/26 | 0.660 mm | 1.467 px | 5.40 mm |
| C | 22/22 | 2.469 mm | 1.429 px | 3.18 mm |
| D | 26/26 | 2.386 mm | 1.370 px | 3.07 mm |

A–C informed development. An earlier A fit missed a corner by 6.7 px.
C initially missed the parcel. D cleared the image and measurement checks
on its first attempt. The original 0.46 m wide volume failed the G1 test.
Expanding it left only 9.8 mm of floor margin in A against a required
24 mm. Moving the fixture route 0.13 m farther inside the observed floor
allowed the new 0.8 × 0.8 × 1.52 m volume. Each change required a new
revision. No image, camera or box fit changed for this step. These results
apply to the synthetic fixtures only.

## Compare a scene to the phone and fit its appearance

Keep the original photos, camera solution, metric frame, split and checks
fixed across revisions. Preserve the earlier geometry report even when a
subsequent appearance fit improves RGB. A photometric score cannot establish
distance, support, mass or friction. This workflow uses the native Sim2
RGB-D renderer. Its simulated depth tests model visibility only. A monocular
phone supplies no independent depth measurement here.

In the activated authoring environment above, install the pinned AHA-3D
helpers for `bake` and `relight`. The simulation and `compare` do not
import AHA-3D. No video or model needs to leave the machine.

```sh
uv pip install --no-deps -r dimos/perception/survey/requirements-appearance.txt
dimos real2sim compare capture world/room.json world/scene.usda baseline
dimos real2sim bake capture world/room.json world/scene.usda swatches.json materials
```

The exported `room.json` supplies the metric transform and reserved images.
For a separately reviewed reconstruction, supply a `PhotoSet` JSON instead.
It contains the SHA-256 of `clip.json` as `clip_sha256`, a `views` map from
exact frame name to metric `CameraView`, and non-overlapping `fit` and
`check` image lists. Each view specifies `center` in metres,
`camera_from_world` as a 3×3 rotation, `intrinsics` as [f, cx, cy, k],
`width` and `height`. All views use one lens. The optical axes are right,
down, forward. Checks share the reconstruction and may be correlated.

Define a rectangle per observed material in `swatches.json`. Replace the
examples with measured surfaces and actual fit images. The origin is the
top left. Right and down span the patch in metres. The visible normal is
down cross right. Set the depth tolerance from the uncertainty of the fit.

```json
{"oak":{"images":["frame_00000008.jpg"],"origin":[-0.4,0.2,0.74],"right":[0.8,0,0],"down":[0,-0.4,0],"width":768,"tolerance_m":0.008,"min_coverage":0.95,"tile":true}}
```

Inspect the observed masks before using filled pixels. AHA-3D erodes
boundaries, removes low-frequency shading when requested, fills gaps and
optionally creates a repeatable tile. An occluder absent from the model can
still leak into a texture. Check the coverage and physical repeat size in
`materials.json`. The bake produces PNGs. An author must bind them to UV
meshes in the editable USD and place each movable visual under its rigid
body. Keep the collision shapes independent. Inspect both at a second pose.
Preserve the source file and write the new layer as `world/textured.usda`.

For `lights.json`, select at least two fit views and disjoint groups of
static direct lights in the layer. The native camera supports more light
types than the classic MuJoCo viewer. Compare images through the target
camera. AHA-3D estimates light weights from rendered probes. DimOS re-renders
the candidates and keeps the lowest measured fit error including the baseline.

```json
{"images":["frame_00000008.jpg","frame_00000016.jpg"],"groups":{"east":["/world/illumination/window"]},"probe_stops":1.0,"max_change_stops":2.0}
```

```sh
dimos real2sim relight capture world/room.json world/textured.usda lights.json world/selected.usda
dimos real2sim compare capture world/room.json world/selected.usda review --check
```

Use a new sibling layer so relative asset paths stay valid. Inspect
`selected.lights.json` for the trials and `review/scores.json` for the
reserved views. Each output preserves RGB, the rectified photo, absolute
error and optical depth. RGB error includes missing geometry inside the
valid lens mask. Never select a candidate by reusing the reserved score.

For a Sim2 blueprint, pass the recorded `scene_revision` to
`dimos.simulation.scenes.surveyed_room.reviewed_usd(path, revision)`.
It checks the layer and referenced assets before constructing Sim2 mesh
sidecars. Bind that model to `SurveyedRoom.blueprint(usd=model)`. This
validates asset identity only. Use `load_room` for the metric export.
Rebuild and qualify the navigation map, swept clearances, contacts and
task whenever geometry changes. An appearance-only edit also needs
camera and perception checks before using the revision for evaluation.

## Inspect a closed LiDAR survey

Run this locally on the database containing the raw LiDAR and IMU streams.

```bash
dimos real2sim inspect-walk memory.db --odometry-stream lio_sensor_odometry
```

The command calls `dimos.perception.survey.capture.inspect_walk`. The default pose
channel is `odometry`. A blueprint may remap the sensor output while recording
pelvis odometry on `odom`. Select the sensor stream explicitly and pass
`--prefix` for a shared namespace. The JSON report identifies the selected
channels, their frames, gaps, overlap and last map. Check camera timestamps
and calibration separately before fusing depth or projecting color.
