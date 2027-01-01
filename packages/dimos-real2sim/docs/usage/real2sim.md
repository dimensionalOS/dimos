# Real2Sim from video with optional LiDAR

**The portable result is one USDZ.** The first entry, `scene.usda`, contains
ordinary editable OpenUSD. The remaining entries are relative assets such as
textures. A simulation consumer can load the package directly. The author
keeps the original inputs, decisions, layered sources, and reports separately.

| Who | Responsibility | Result |
| --- | --- | --- |
| Survey tools | Recover video poses and set scale from surveyed lengths, markers or LiDAR | Fixed cameras and measurements in a common metric frame |
| Engineer or coding agent | Decide which objects exist, how they work and which measurements to trust | An explicit USD program and its authored layers |
| Sim2 tools | Import, render, measure contacts, diagnose disagreements and package the candidate | A revision with evidence for each claim |
| Consumer | Use a selected revision in an ordinary simulation | A scene without a reconstruction dependency |

A recording does not determine object identity, hidden anatomy, true mass
or friction. The author makes those decisions. dimOS exposes the same
operations to Python, the CLI and an agent. The system can also inspect
an externally authored stage. It never needs a robot connection.

## Install

Use Python 3.12 on Apple Silicon (macOS 14 or newer) or Linux x86-64.
The wheel contains the CLI, survey and scene libraries, both guides,
offline viewers and USD schema. The tools run locally without a model,
robot drivers or the dimOS agent.

To install just the package from a checkout at this revision, run the following
from the repository root. The lockfile selects compatible native dependencies.

```sh skip
uv sync --locked --package dimos-real2sim --python 3.12
source .venv/bin/activate
uv pip check
dimos real2sim --help
dimos real2sim guide
dimos real2sim guide --video
dimos real2sim guide --reviewer
```

For a published release use `python -m pip install dimos-real2sim` in a
clean environment. The full workflow needs both pycolmap and the MuJoCo USD
importer. The latter provides wheels for Python 3.11 to 3.13 on the platforms
above. Camera rendering also needs a working graphics context.

Import measurements from `dimos.real2sim.survey` and authoring and checks
from `dimos.real2sim.scenes`. Scene programs from earlier PR revisions
used `dimos.perception.survey` and `dimos.simulation.scenes` for these
functions. Update those imports when rebuilding an old project.
An existing USDZ can be opened by a compatible consumer without this package.

The installed `dimos real2sim guide --video` prints the
[phone-only example](/packages/dimos-real2sim/python/dimos/real2sim/guides/video.txt)
with a generated clip. Try the [video and LiDAR workbench](/examples/real2sim/README.md)
for a complete build, a negative control and a standalone physics and camera replay.

## Capture and register

Use a fixed lens and walk lateral arcs with overlapping texture at more
than one elevation. Record centimetre-scale details close up, including
the underside, interior, mating faces and label. Keep the scene static
between the video and the LiDAR walk, or identify moved parts separately.
A shared clock between visits is unnecessary. Raw scans require a timed
trajectory for their own visit.

Before selecting fit frames, put inclusive decoded frame ranges in
`reserved.json`, for example `[[181,252],[630,710]]`. Hold back novel
angles. Preserve the source and keep derivatives local.

### Review the fit

Register the video first to inspect the camera poses before selecting
references. Both preparation commands can reuse this directory.

```sh skip
dimos real2sim register walk.mp4 fit --exclude reserved.json --max-size 0
```

Inspect `fit/fit-review.json` and the corresponding images. Compare the
fastest steps with elapsed time, shared tracks and optical depth. Look
for a camera that leaves the room and returns even when the overall
reprojection error is small. Distances are still in relative units.
The report covers all registered poses and lists missed images.

For a turn with little overlap, keep the same holdouts and add fit samples
around the gap. In this example the 2 Hz sample stays in every bin. The
sharpest frame in each quarter of the bin inside the refinement ranges
also enters the new fit. Overlapping ranges never reintroduce an excluded
frame. The reserved sampler still runs at 2 Hz.

```sh skip
printf '[[116,180],[253,320]]\n' > turns.json
dimos real2sim register walk.mp4 dense --hz 2 --max-size 0 --exclude reserved.json \
  --refine turns.json --subdivisions 4
```

The product of the rate and subdivisions may be at most 12 Hz. Inspect the
new fit and prepare a new survey before authoring. More frames from a pure
rotation cannot supply the baseline for triangulation. A sideways pass
with overlapping scene features can.

For an existing capture with a saved sparse model, run
`dimos real2sim review-fit fit fit-review.json` to compute the same diagnostics
without repeating registration. This writes the report in the current
directory, outside the capture. Keep `fit/review.json` for landmark observations.

For confirmed errors, add a `reject_views` map to the preparation
calibration, for example
`{"reject_views":{"frame_00000032.jpg":"pose across the room, repeated shelf mismatch"}}`.
Each key names a registered fit image. Keep the original capture intact.
Check `extracted`, `registered` and `fit` in the resulting `survey.json` so
excluded references remain visible in the coverage report.

### Video without LiDAR

Choose a level printed square and a separate verification square, or
identify measured landmarks. The [phone walkthrough](/packages/dimos-real2sim/python/dimos/real2sim/guides/video.txt)
generates both examples. With two horizontal AprilTags, for example, put
`{"family":"DICT_APRILTAG_36h11","reference":1,"width_m":0.14,"verify":2,"verify_width_m":0.14}`
in `anchors.json`, replacing the IDs and measured outer widths.

```sh skip
dimos real2sim prepare-video fit survey --anchors anchors.json
dimos real2sim inspect survey inspection --capture fit
```

For a marker survey with exclusions, pass `--calibration site.json` instead
and put the anchor settings under `anchors` alongside `reject_views`.
For an unmarked site, use `fit/review.json` for image observations and
known distances, then use `world` in `site.json` to name three level
landmarks defining the origin, +X direction and +Y side. Run
`dimos real2sim prepare-video fit survey --calibration site.json`.

The inspector shows triangulated corners or landmarks. The survey includes
`photos.json` and `survey.json` with the frozen camera fit and transform.
Use `--capture fit` for `workspace`, `inspect` and `check-views`. In the
examples below replace `survey/capture` with `fit`, omit `--lidar` and
skip operations on `points.npy`. After freezing the scene, run
`dimos real2sim check-views walk.mp4 survey reserved --capture fit`.

### Video with LiDAR

To register and align in one step, start from the original video.
To reuse the fit above, run `dimos real2sim prepare fit lidar.npy survey`
with any `--calibration site.json` and pass `--capture fit` to the inspector.

```sh skip
dimos real2sim prepare walk.mp4 lidar.npy survey --exclude reserved.json
dimos real2sim inspect survey inspection
```

`prepare` accepts a video or an already registered capture directory.
It selects the sharpest frame in each time interval and uses a shared
SIMPLE_RADIAL lens, sequential SIFT matches and sparse bundle adjustment.
The default `--hz 3` controls time sampling. The default `--max-size 0`
keeps the original upright resolution. `--revisits 6` adds appearance-based
matches outside the sequential neighbourhood.

| File | Meaning |
| --- | --- |
| `survey/capture/` | Original frame indices, images, timestamps, COLMAP features and sparse map. Reused captures stay in their original folder. |
| `survey/points.npy` | The metric XYZ samples used for measurement. No surface has been reconstructed here. |
| `survey/photos.json` | A `PhotoSet` with one fixed optical camera per retained fit image. |
| `survey/survey.json` | Input hashes, registration coverage, sensor frames, alignment candidates, residuals and hashes of the frozen fit basis. |
| `inspection/index.html` | Local point viewer with camera overlays, height cut and measurement. Pick two returns to obtain crop coordinates. |

The shape of `lidar.npy` is N×3 in metres, Z up. PLY and PCD point clouds
use the same contract. An existing closed dimOS SQLite or MCAP dataset
can supply the last registered map, or raw scans with odometry and a rig.
Only read trusted recordings. For a raw walk first check channel names,
timestamps, frames, overlap and pose gaps.

```sh skip
dimos real2sim inspect-walk walk.mcap --odometry-stream lio_sensor_odometry
dimos real2sim prepare walk.mp4 walk.mcap survey --calibration rig.json
```

`inspect-walk` inspects the full dimOS recording profile with `lidar_raw`,
`imu_raw`, odometry and `global_map`. A recording with only raw scans and
odometry can go directly to `prepare` with its two stream names in the rig.

An example `rig.json` for a sensor with the same origin and axes as its
odometry child follows. Supply the actual transform for the recording.
The quaternion is XYZW. The translation and rotation map sensor coordinates
into the pose child. The clock offset is added to each point timestamp.
An absolute return timestamp takes precedence over a nanosecond offset,
then the scan timestamp. The report counts samples outside the trajectory.
Position uses linear interpolation and rotations use spherical interpolation.

```json
{
  "rig": {
    "scans": "lidar_raw",
    "poses": "lio_sensor_odometry",
    "translation_m": [0, 0, 0],
    "rotation_xyzw": [0, 0, 0, 1],
    "clock_offset_s": 0.0
  }
}
```

For an already registered map select `{"map_stream":"map"}` in place of
`rig`. Never apply the trajectory twice. The agent can inspect the complete
input schema with `Calibration.model_json_schema()` from
`dimos.real2sim.survey.prepare`.

### Alignment and calibration

Without supplied ties, registration proposes a similarity transform from
sparse visual tracks, selected stereo pairs and common horizontal surfaces.
It considers several orientations, scores surrounding surfaces and refines
point-to-plane distances. Compare the alternatives, the coverage at each
end of the room and the reprojected scan in the inspector. An identical
pair of desks can leave a half-turn ambiguous. A low nearest-surface
residual alone cannot certify the orientation.

There are three independent ways to constrain a result.

- **Known lens.** Optional `intrinsics` uses the existing dimOS
  `CameraIntrinsics` fields at the extracted upright resolution.
  `width`, `height`, `fx`, `fy`, `cx`, `cy` use OpenCV pixel centres.
  SIMPLE_RADIAL accepts equal focal lengths and a first radial coefficient
  `distortion: [k1, 0, 0, 0, 0]`. Use a rectified video and its matching
  calibration for other lenses. Supplied optics are fixed throughout
  pose estimation and bundle adjustment.
- **Static ties.** Set `fit` to a map of three or more non-collinear
  named features. Each feature has `lidar_m` and `pixels` keyed by three
  or more original fit filenames. Give other features in `check` to
  measure residuals independently. In `alignment.ties`, `basis` identifies
  the global fit for initialization and the final corrected cameras for
  check features. The top left pixel centre is
  `[0.5, 0.5]` in these original, distorted images.
- **Known marker.** An optional `anchors` object supplies `family`,
  `reference`, `width_m`, `verify` and `verify_width_m` for two horizontal
  printed markers. Only the reference sets scale. Adding a surveyed
  `lidar_from_tag` rigid pose maps its centre and axes into the scan.
  Tag X follows the printed top edge to the right, Y points toward the
  top of the code and Z out of the paper. Do not mix a surveyed pose
  with fit ties.

If a close pass drifts away from an otherwise aligned walkthrough, register
that interval on its own observations. In the calibration JSON add
`"arcs": [{"first": 240, "last": 380, "fit": {…}}]` with the same static
feature format. Cite only fit frames inside the inclusive interval. Use
disjoint intervals, multiple camera positions and at least three non-collinear
points. One robust similarity maps the entire arc to metric space. It changes
neither the measured lens nor the relative shape of the trajectory within
the arc. Inspect all before and after reprojection errors in
`survey.json → alignment.arcs`. The global sparse-track residual still
describes the original global alignment. Boundaries can be discontinuous.
The audit applies the same frozen correction by decoded frame index without
fitting to withheld views. Keep separate landmarks for independent checks.

### Joint camera and object fit

Use `objects` alongside the static ties when the same object is stationary
throughout several views. Give the bottom centre or another measured origin
in map metres and supply yaw in radians. A track pairs a known offset in
the object's local frame with raw distorted pixels in two or more registered
fit photos. Mark at least two points with different horizontal offsets.
Alternatively supply a known printed square. The detector measures the four
oriented corners in the fit images. The centre of the printed code is the
origin, +X points right and +Y points up the page. A tag used this way
participates in the fit and cannot serve as independent verification.

Add a section like the following to the `prepare --calibration` file, using
your own measurements and frame names.

```json
{
  "objects": {
    "crate": {
      "position_m": [0.3, 0.6, 0.74], "yaw_rad": 0.15,
      "tracks": {
        "left": {"local_m": [-0.1, 0, 0.12], "pixels": {"frame_00000008.jpg": [301, 404], "frame_00000030.jpg": [352, 411]}},
        "right": {"local_m": [0.1, 0, 0.12], "pixels": {"frame_00000008.jpg": [389, 420], "frame_00000030.jpg": [448, 429]}}
      }
    },
    "label": {
      "position_m": [-0.1, 0.5, 0.74], "yaw_rad": 0.0,
      "tag": {"family": "DICT_4X4_50", "marker_id": 4, "width_m": 0.1}
    }
  }
}
```

The solver starts from independent camera arc fits. Without explicit arcs
the global `fit` ties anchor a single arc over the entire clip. One robust
least-squares fit minimizes pixel residuals for both the surveyed points
and the rigid objects. It varies one similarity per arc and one shared X, Y
and yaw per object. Heights, object dimensions and lens parameters stay
fixed. Views outside explicit arcs keep their global pose. Repeated features
link passes, even when the object itself is absent from the laser survey.

Inspect `alignment.arcs` and `alignment.objects` in survey.json. The
`independent_px` residual uses the independent arc and starting object
pose. The `after_px` residual uses the joint solution. These are training
residuals. Reserve separate images or tracks for validation. A workspace
exports the resulting poses in `object_poses.json` for direct use with
`author.transform(stage, "/world/crate", **poses["crate"])`.
Geometry, appearance, support and contact shapes still need authoring.

### Independent marker measurements

When LiDAR supplies the scale, measure the tags afterwards. This command
takes no width prior. It saves the four lengths and corners per marker,
original detections, rejected views and residuals. Use the actual family
and IDs. A width measures the outer square of the code, excluding margin.

```sh skip
dimos real2sim markers survey/capture survey/photos.json tags.json \
  --family DICT_4X4_50 --id 4 --id 9
```

To revise the alignment, reuse `survey/capture` as the first positional
argument to `prepare` with the new calibration and a new destination.
A different lens requires the original video. For an incomplete camera
solution use `dimos real2sim recover survey/capture retry`, then prepare
from `retry`. Pass `--capture retry` to `inspect` and `check-views`.
Track every unregistered image.

### Mark shared features before alignment

A view of one wall, two identical desks, or a moved cabinet can produce a
plausible nearest-surface error at the wrong site coordinates. Use measured
correspondences to establish the frame. The editor works offline, before any
scan alignment, with plain XYZ or a recording. Use the existing `survey/capture`
if available. Otherwise register just the video first.

```sh skip
dimos real2sim register walk.mp4 capture --max-size 0 --exclude reserved.json
dimos real2sim ties capture lidar.npy landmarks
```

Open `landmarks/index.html`. Pick a visible return on a fixed corner. Click
that same corner in at least three original fit images with a wide baseline.
Use the zoom controls for small details. Add features across the whole
scene, including different heights and both ends of a long room. Use three
or more non-collinear features for alignment. Assign other features to
**Independent check**. Moving objects make poor references.

Export `calibration.json`, then use the same capture. A second editor run
can reopen that file using `--calibration calibration.json`. Only the
original fitting photographs enter this page.

```sh skip
dimos real2sim prepare capture lidar.npy aligned --calibration calibration.json
dimos real2sim inspect aligned inspection --capture capture
```

For a known lens, pass `--calibration optics.json` to `register`. For raw
scans, substitute the recording path in both commands and pass
`--calibration rig.json` to `ties`. The editor retains the registered
lens and supplied rig in the export. `--max-points` limits the display
copy. Zoom and cut away upper layers to select the actual surface. Inspect
each feature’s measured 3D residual, reprojection and leave-one-out error in
`aligned/survey.json`. The check features do not determine the transform.
Keep reserved intervals untouched until the candidate is frozen. Then use
`dimos real2sim check-views walk.mp4 aligned reserved --capture capture`.

## Run an author and a reviewer

After inspecting registration, initialize one workspace for the assignment.
If you prepared from a separate registered capture, add `--capture capture`.
Pick a number of views for each development round. Omitting `--views` uses
all fit images. The panel is sampled over the walkthrough. Check its coverage
and edit the filenames in `work/workspace.json` before the first review.

```sh skip
dimos real2sim workspace survey work --views 8
dimos real2sim tools --workspace work
```

For `run`, install the agent alongside the same tools with
`uv sync --locked --only-group real2sim --python 3.12` from the repository root.
Only `run` uses the dimOS agent. Its Node runtime requires the source checkout,
Node 24 or 26 and npm 11.10 or later. Run `dimos agent version` in the
activated environment to install the locked Node dependencies and build
the agent before working offline. Configure a model capable of reading
images and using tools. Python wheels include both guides for other clients.

```sh skip
dimos real2sim run work --task "Model the workshop, including the open tray and each loose part. Test insertion and release."
```

The runner calls
`dimos agent run --profile general --cwd …` twice, with separate conversation
IDs. The agent's provider receives its inputs. For private data use an approved
local configuration. Separating conversations avoids shared chat history.
It does not isolate a filesystem. Keep prior scenes and audit material outside
the authoring environment.

The first conversation invokes `/skill:real2sim`. The author inspects the
fit images and available measurements, records observations and builds the scene.
dimOS freezes the result as `initial` and measures the exported USDZ. The
second conversation invokes `/skill:real2sim-review`. The reviewer inspects
the photographs, renders, contact geometry and unexplained regions, records
findings in `review.md`, edits the program and rebuilds. dimOS freezes and
measures `refined` on the same fit views and passage plans. Read the
differences before choosing a revision. The last scene need not be the best.
Running again with the same brief reuses completed reviews and starts the
first unfinished conversation. Use a new workspace for a different task.

### Work with another client or resume a partial session

Both sets of instructions and all the Python operations ship with the
`real2sim` extra. With any local coding client, supply the brief and
`dimos real2sim guide` in the workspace. Hand a second client the same
directory and `dimos real2sim guide --reviewer`. Keep each export under
a new revision name. The following commands show where each handoff occurs.

```sh skip
# After the author has built work/scene.usda
dimos real2sim review work initial
# After a different reviewer has inspected and edited the working scene
dimos real2sim review work refined --parent initial
# Only once a candidate has been selected
dimos real2sim audit work refined walk.mp4 independent
```

To apply measured properties, pass `--physics measured.usda` to each
`review`, or once to `run` for both reviews. A new review uses the base scene
unless you supply the layer. The review records the layer file's
`physics_sha256` and the imported mass and friction in `delivery`. Keep the
measurement evidence with the source. The renders, probes and audit use
the same frozen USDZ. To compare a different calibration, use a new review
name and `--parent`.

| Workspace file | What persists |
| --- | --- |
| `workspace.json`, `cameras.usda` | Relative survey and capture locations, input hashes, fit panel and a separate stage with all registered fit cameras. The USD cameras use rectified optics. Original distortion remains in the survey. |
| `inventory.json` | Stable instance IDs with descriptions and fit image names. Include a target prim, intended support and uncertainty where known. |
| `build.py`, `tools/*.py`, `scene.usda` | Editable working source. See [the authoring library](/packages/dimos-real2sim/docs/usage/real2sim-authoring.md) for measurements, contact and visual geometry, and sharing local helpers. |
| `probes/*.json` | Named [passage tests](#verify-behaviour-and-ship-one-file) in world coordinates. An empty set means no physical test was requested. |
| `reviews/NAME/` | Frozen USDZ, source scripts and notes, input snapshots, supports, tests and `review.json`. The packaged layer contains the texture assets. Keep the external survey and any other build inputs with the workspace. |
| `reviews/NAME/fit/index.html` | Interactive full-resolution images, object selection, discrepancy overlays and suggested next views. |
| `independent/audit.json` | Candidate identity, every reserved camera registration outcome, measured RGB if registered, and repeated physical tests. |

For example, the author can enter a part before it has geometry.

```json
{
  "tray": {"description":"open blue tray", "views":["frame_00000008.jpg"], "prim":"/world/tray", "support":"/world/table"},
  "pin": {"description":"brass pin", "views":["frame_00000009.jpg"], "note":"tip occluded"}
}
```

A child review retains parent IDs omitted from the working list. A missing
instance has no matching imported geometry. An unseen instance has geometry
but no visible pixels in the chosen panel. A visible instance still requires
visual and physical review. The inventory reflects the author's observations.
It cannot prove that the author noticed every object. Check the original views
and unexplained regions independently. Negative RGB deltas indicate less error.
Object masks can change between revisions, so inspect the full views too.

An audit reopens the frozen package with the same survey, supports and tests,
registers excluded intervals separately and scores registered views. Keep the
registration count beside the score. If the audit prompts further edits, use
new unseen footage for the next independent evaluation.

### Compare frozen revisions side by side

Keep the clock, input list and scope of each checkpoint with the source.
When starting from a prior USDZ, include it as the first column. Use
`check-views` once after authoring. The registered views, source photographs
and calibration stay fixed across all revisions.

```sh skip
dimos real2sim check-views walk.mp4 survey reserved --capture fit
dimos real2sim compare reserved/capture reserved/photos.json \
  work/reviews/initial/scene.usdz comparison --check \
  --also work/reviews/refined/scene.usdz
```

Repeat `--also` in chronological order. Open `comparison/index.html` to
switch frames or compare overlays. Each numbered folder holds its own
full review. `revisions.json` lists the scene revisions, calibration hash
and per-image error. Without `--also`, the single-scene output is unchanged.
Use `reserved/registration.json` to account for every failed localization.

For a fit review, use the same command with the fit capture and fit photo
set and omit `--check`. The object list prioritizes physical errors, then
the contribution to the whole image error. For each view the contribution
is the object's summed absolute RGB error divided by all valid channel
samples in that view. It counts as zero when the object is absent. The
mean contributions plus unassigned rays sum to the reported mean RGB error.
Local object error measures visible pixels only.

## Model explicitly

With a scan, use measurement operations on selected sets of points. Change
the illustrative bounds to the region visible in the inspector.

```sh skip
dimos real2sim measure survey/points.npy faces \
  --low -0.7 -0.5 0.6 --high 0.7 0.5 0.8 --normal 0 0 1 --resolution-m 0.002
dimos real2sim measure survey/points.npy clusters \
  --low -0.7 -0.5 0.77 --high 0.7 0.5 1.3 --resolution-m 0.025 --count 3
```

`faces` separates parallel layers, `plane` fits an orthogonal plane,
`footprint` estimates a horizontal plan rectangle, and `arc` fits the
circle seen in a band of returns. A visible patch can establish a surface
without establishing thickness. Keep alternatives for occluded geometry.

Crop a band above the measured support, then use `clusters` to find
disconnected groups of returns by horizontal proximity. The radius is
`--resolution-m`. The CLI reports bounds by sample count. Python
`dimos.real2sim.survey.measure.clusters` returns the point sets for
further fits. Touching or stacked shapes can project into one group.
Missing returns can split a shape. Inspect the corresponding photos.

Author a standard OpenUSD scene in metres with Z up and a default prim.
Break it into stable, named parts. For an open tray the base, walls,
lips and grips share one free body. Each item in the tray is another
free body. Give every body the intended mass, centre of mass, principal
axes and inertia, with provenance for assumptions. Use separate contact
and visual geometry. A rigid contact can be guide-purpose so it does not
appear in the Sim2 camera. Inspect both representations in the imported
model. Include a `DimosSpawnAPI` transform with a guide volume for each
mount used by the blueprint.

A texture belongs to the actual modelled surface. In particular, keep
wood continuous under movable items. Never use a wall-sized view of a
room to stand in for its contents. No TSDF, reconstructed surface mesh
or splat field is produced from the range samples. Authored meshes such
as turned profiles remain ordinary editable assets.

### Compare and repair

```sh skip
dimos real2sim inspect survey geometry --scene candidate.usda
dimos real2sim compare survey/capture survey/photos.json candidate.usda pass01 \
  --lidar survey/points.npy --supports supports.json --tolerance-m 0.02
```

The support file maps prim paths to the intended supporting prim, for
example `{"/world/Bottle":"/world/Bench/top"}`. A null value makes no
support claim. `geometry/index.html` shows the compiled contact outlines
over the returns and calibrated photos. Its sample limit affects the
display only. The overlay includes hidden outlines. Read `unshown` in
`index.json` for unsupported shapes.

Review `pass01/index.html` locally. The source and Sim2 image are aligned
at the original raster, with the photo rectified once. The raw RGB score
uses valid source pixels, including missing rendered surfaces. Select a
named item, try its complementary camera angles and click the image for
the imported owner. Hover over the paint, cap or label to compare their
median sRGB values. Each `views[image].surface_colors` entry uses an index
into `geometry_paths`. Pixels touching another shape are excluded. This
is colour under the observed illumination. Use it to select a finish only
after checking alignment. Judge the full image again after relighting.

Review both queues in `scores.json`.

- `objects` reports support gaps, penetrations, visible area, colour
  residuals, rendered edge distance to photographic edges and depth on
  shared rays. Distance to the nearest photo edge is a diagnostic. An
  independent silhouette annotation is stronger evidence.
- `unexplained` groups spatially consistent range discrepancies across
  views. A missing object has no rendered pixels to select. Investigate
  these clusters separately. They can also indicate bad registration.
- Cyan outlines show Sim2 boundaries. Orange is too near, violet too far,
  yellow a return with no matching render. All signed depths are rendered
  minus measured optical Z. Use a discrepancy tolerance justified by the
  measurement uncertainty.
- `--visibility 5 0.02` masks samples more than 20 mm behind a closer
  return in a five-pixel neighbourhood. This example helps with combined
  scans through sparse foregrounds but also removes real edges. Compare
  `raw_projection` to `depth`, including counts. Empty rays stay unknown.
  `--depth-set` reads measured registered depth, and `--stereo` uses an
  estimate from the fit frames. Choose one depth source.

Repair a shared camera error first. For a tracked rigid item on a known
support, `fit-pose` solves XY and yaw using original pixels and a
`PosePlan` in `dimos.real2sim.scenes.pose_fit`. For 3D surfaces,
`fit_on_support` in `dimos.real2sim.survey.alignment` solves the same
degrees of freedom by robust ICP. Both leave support height fixed.
Keep the candidate separate and repeat the contact checks.

### Fit surface appearance

Define metric rectangles on modelled surfaces. The origin is top left,
`right` and `down` span the patch, and `down × right` faces the observer.
Use a named object of `Swatch` definitions for `swatches.json`.

```json
{
  "ash": {
    "images": ["frame_00000000.jpg", "frame_00000008.jpg"],
    "origin": [0.30, 0.365, 0.764],
    "right": [0.33, 0, 0],
    "down": [0, -0.52, 0],
    "width": 400,
    "tolerance_m": 0.0013,
    "margin_m": 0.006,
    "min_coverage": 0.25,
    "remove_shading": true,
    "tile": true
  }
}
```

```sh skip
dimos real2sim bake survey/capture survey/photos.json candidate.usda swatches.json materials
```

Bake from fit views only. Project through the recovered cameras and
test visibility against simulated optical depth. Inspect each observed
mask. Missing occluders can leak into an image. With `tile` enabled, a
fully observed rectangle is made periodic. Bind it at the `repeat_size_m`
reported in `materials.json`. A unique sign can instead use `tile: false`.
Its unobserved holes are interpolated and remain marked in the mask.
The author chooses UVs and binds the PNGs to the corresponding prims.

Group lights by physical source. In `lights.json` use a list `images`
and a map `groups` from group names to disjoint lists of light prim paths.
For example, a window consists of several emitters. `relight` renders a
fixed contribution and one basis per group, fits their powers jointly,
then measures the result in the actual camera. The unmodified baseline
competes with all refinements. Read `selected.lights.json` for rank,
trials, exposures and raw errors. Lights cast shadows by default. Use
`UsdLux.ShadowAPI` to disable them per light. For `relight` and `fit-pose`,
extract textured USDZ files with their assets first. Provide the entry
layer as input and write a sibling layer to retain the assets.

```sh skip
dimos real2sim relight survey/capture survey/photos.json textured.usda lights.json selected.usda
```

#### Separate camera response, lighting and paint

When a material changes color as you refine the lights, start from its
original texture. For a diffuse finish visible in both light and shade,
add `diffuse_pairs` to the light plan. Each pair names the same visual
geometry in two rectangles on one rectified photo. Use `[x0,y0,x1,y1]`
in pixels with exclusive upper bounds. Check the photograph and the
simulated ownership overlay. Avoid reflections, markings and clipping.
Use more than one surface and a range of brightnesses.

```json
{
  "images": ["frame_00000000.jpg", "frame_00000001.jpg", "frame_00000002.jpg", "frame_00000003.jpg"],
  "groups": {"window": ["/world/window"], "ceiling": ["/world/lamp"]},
  "max_change_stops": 2,
  "diffuse_pairs": [
    {"image":"frame_00000000.jpg","prim":"/world/wall","lit":[40,20,80,60],"shaded":[100,20,140,60]},
    {"image":"frame_00000001.jpg","prim":"/world/floor","lit":[30,90,60,120],"shaded":[80,90,110,120]},
    {"image":"frame_00000002.jpg","prim":"/world/wall","lit":[80,20,120,60],"shaded":[10,20,50,60]},
    {"image":"frame_00000003.jpg","prim":"/world/floor","lit":[60,80,90,110],"shaded":[120,80,150,110]}
  ]
}
```

In this mode `relight` fits one exposure, white balance and bounded tone
curve to the baseline patch medians, following
[SceneAnything §3.6](https://arxiv.org/html/2611.25340v1#S3.SS6) and
[supplement S1](https://research.nvidia.com/labs/rtr/project/sceneanything/supplementary.pdf).
The input is linearized 8-bit Sim2 output. The fitted response describes
the difference between the two cameras and cannot recover clipped detail
or absolute reflectance. For a changing exposure, supply `exposure_offsets`
as a map of every image to its measured change in stops. Omit it for a
fixed exposure. Copy `camera_response` from the receipt into subsequent
plans for the same capture. Keep the offsets, rectangles and order fixed.

Every fourth image in plan order is reserved for checking the response
and lighting. All images must be survey fit views. The remaining paired
medians drive the light fit and proposal selection. Only USD light
exposures change. In the receipt, compare the following with the baseline.

- `reflectance_gains` follows the recorded `diffuse_pairs` order. Each
  entry gives lit then shaded RGB ratios relative to the authored finish.
  A clipped render gives `null`. If the two estimates disagree, revisit
  the light sources and shadow geometry before changing the paint.
- Compare `fit_pair_mae` with `check_pair_mae` when a fourth image exists.
  These measure patch medians with the fixed camera response. `rgb_mae`
  and `compare` retain the raw, full-frame Sim2 measurement.
- Treat the selected layer as a proposal. Inspect the same views and
  surfaces independently before keeping a change. A camera correction
  in the receipt never changes the pixels a robot sees in Sim2.

### Verify behaviour and ship one file

State a concrete interaction. A passage file describes the free body's
origin in metres, with its initial orientation. A test sweep holds the
other bodies still and then releases them under gravity at the last point.

```json
{"subject":"/world/item","support":"/world/bin/base","waypoints":[[0,0,0.3],[0,0,0.08]]}
```

```sh skip
dimos real2sim probe selected.usda passage.json trial.json
dimos real2sim pack selected.usda room.usdz > delivery.json
dimos real2sim probe room.usdz passage.json release.json
dimos real2sim check-views walk.mp4 survey reserved
dimos real2sim compare reserved/capture reserved/photos.json room.usdz review \
  --check --lidar survey/points.npy --supports supports.json
```

`probe` returns the first blocking pair or the measured support contacts.
Failed and unknown outcomes exit nonzero. Record sampling step, clearance
and uncertainty. A passing result says nothing about a particular grasp,
robot motion or real-world stability. Test at least one planted failure.

`pack` flattens layers and references, localizes the assets, compiles the
result, and writes a USDZ with an ASCII first entry. Keep textures and
other files to be copied inside the source scene directory. Use `--physics
measured.usda` to overlay a stronger layer before packing. Author measured
mass and inertia on the rigid prim and bind a physics material with
`physics:dynamicFriction` to contacts. Inspect `mass_kg` and
`sliding_friction` in the receipt. This is a path for identified physical
properties. Identification itself requires additional observations.
Keep original source layers when composition history matters. Extract the
archive together to edit the flattened scene, then repackage it.

`check-views` localizes the excluded frames by matching them to frozen
fit descriptors and triangulated points. Reciprocal matches and forward
and backward optical flow from neighboring fit images provide 2D–3D
correspondences. The final pose must meet COLMAP's mapper support
criteria after reprojection with positive depth. Check `rejected_references`
and inspect each query's `reference_matches` for triangulated features,
reciprocal SIFT matches and additional optical flow matches from adjacent
images. When two fit views bracket the query, `adjacent_shared_tracks`
counts landmarks they have in common. `mapper_inliers_by_source` splits
accepted correspondences into SIFT and optical flow after deduplication.
Compare sharpness, mapper inlier ratio and image coverage alongside the
residuals. The fit stays frozen. A missing pose contributes no image score.
Report successful and requested counts from `reserved/registration.json`.
Unregistered check views stay unresolved. Review the exported file from
a clean location, including reset, movement and the exposed surfaces.
A revision binds the flattened layer and its asset bytes. Do not equate
it with the hash of the zip or of a source layer.

## Python and simulation consumers

The CLI calls normal Python functions. No service is involved.

```python skip
from pathlib import Path
from dimos.real2sim.survey.prepare import prepare
from dimos.real2sim.scenes.package import pack_scene
from dimos.real2sim.scenes.photometry import compare_photos
from dimos.real2sim.scenes.passage import probe_file

survey = Path("python-survey")
photos = prepare(Path("walk.mp4"), Path("lidar.npy"), survey)
# The author supplies the USD and a task-specific passage here.
usd = Path("python-room.usdz")
delivery = pack_scene(Path("selected.usda"), usd)
scores = compare_photos(survey / "capture", survey / "photos.json",
                        usd, Path("python-review"), lidar=survey / "points.npy")
result = probe_file(usd, Path("passage.json"), Path("python-probe.json"))
assert delivery["scene_revision"] == scores["scene_revision"] == result.scene_revision
```

Downstream simulation consumers load the packaged USDZ directly without any
dependence on the survey or authoring steps:

```python skip
from pathlib import Path
from dimos.real2sim.scenes.usd_scene import compile_scene, reviewed_usd, scene_usd

scene = scene_usd(Path("room.usdz").resolve())
model = compile_scene(scene)
```

For an explicitly attested revision, use
`dimos.real2sim.scenes.usd_scene.reviewed_usd(path, revision)`.
The [workbench simulator](/examples/real2sim/simulate.py) shows standalone
MuJoCo 4 stepping, free-body placement, ArUco tag verification and
`FilamentCameraRenderer` frame streaming on the packaged USDZ. Maps, tasks and
robot control remain separate consumers of the selected scene.

## Design references

[AHa-3D](https://arxiv.org/html/2612.15487v1#S4) and its
[released pipeline](https://github.com/KevinXu02/aha-3d/blob/624319a2f43230bc6b29e98d96fbea7a751d8af8/docs/PIPELINE.md)
motivate explicit authoring, complementary views, missing-region and
object queues, signed depth, constrained pose fitting and lighting probes.
Here sparse COLMAP tracks, stereo and measured LiDAR provide evidence.
OpenUSD is the authoring target and Sim2 supplies the comparison cameras.
This implementation does not require the upstream Blender agent, Pi3X
or semantic segmentation models.

[Real2Worlds2Real](https://arxiv.org/html/2611.31098v2#S3.SS2) and its
[authoring harness](https://github.com/real2worlds2real/real2worlds2real/tree/789c25a7978f16bcf15826f52f3e142a93f0dabb/real2sim)
motivate code as the editable source, separable objects and site geometry,
and testing the imported interaction independently of an image score.
These tools implement that subset. They do not reproduce the papers'
benchmarks or infer dynamics from video alone.
