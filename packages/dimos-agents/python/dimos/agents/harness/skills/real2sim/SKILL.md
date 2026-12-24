---
name: real2sim
description: Build or review editable, physical USD scenes from a phone video and metric LiDAR. Use for calibrated survey, explicit object modelling, Sim2 image comparison, lighting, contact checks and portable scene delivery.
---

# Reconstruct a workspace

Deliver one editable USDZ with a text entry layer and local assets. Keep the
capture, authoring code and evidence beside it. Treat an agent or engineer as
the author. DimOS owns the measurements and independent simulator checks.

For a new installation use Python 3.12 and `uv sync --only-group real2sim --python 3.12`.
In a prepared workspace use the installed Python and DimOS commands directly.
Use `dimos real2sim COMMAND --help` for flags. No robot, deployment, model
server or training loop is involved. If a compatible USD already exists,
skip straight to its review. Keep private recordings and their derivatives local.

## When a workspace.json is supplied

You are the first author. Work locally in this workspace. Read brief.txt if present.
The prepared survey replaces the registration instructions below. Resolve survey and
capture relative to this directory. Use only its fit views, metric points and task
brief. Never examine excluded frames or prior scenes. The separate cameras.usda stage
contains the rectified camera poses for inspection. Keep it out of the delivered model.

If object_poses.json exists, load it as `poses`. Apply each measured pose once.
For a group, use `author.transform(stage, "/world/bin", **poses["bin"])` and
model its children in the local frame. For a fitted bin with a bottom-centre
origin, `author.open_container` already creates that group. Pass the fitted
`xyz` as `bottom_center` and `yaw` in radians. A marker origin locates the
printed square. Check the original fit photos and individual residuals in
survey.json before attributing errors to a mesh.

Open overview.jpg for a labelled sample of fit images across the sweep.
Inspect individual original images and crops for details and measurements.

1. Survey the room and record the source inventory **before** constructing the USD.
   Save inventory.json as a JSON object keyed by stable instance IDs. For example:
   `{"bin":{"description":"open box","views":["frame_00000008.jpg"],"prim":"/world/bin","support":"/world/table","note":"underside inferred"}}`.
   For fitted objects, use the ID from object_poses.json and point prim at
   the corresponding origin. Check review.json object_alignment for signed
   world-frame errors after export. Use actual registered fit image names in views. Cite observations for each instance.
   Omit prim for missing objects and support where unknown. One independently placed
   object per ID and prim. Keep uncertain, unresolved and partially seen items visible.
2. Inspect the installed construction signatures before writing build.py.
   The first entries of the tool list describe measurement functions.

   ```sh
   dimos real2sim tools --workspace . | grep -A2 '"dimos.simulation.scenes.author"'
   ```

   With `from dimos.simulation.scenes import author`, start with
   `stage = author.new_stage()` and finish with
   `stage.GetRootLayer().Export("scene.usda")`. Run the program on the
   measured shell and supports before adding loose objects, finishes and
   lights. Ordinary OpenUSD is also supported. Put reusable documented
   functions in tools/*.py.
3. Specify repeatable interaction tests in probes/*.json before review. Each uses
   the existing Passage schema with subject, support and an array of 3D waypoints.
   Use actual world-space body origins. Keep them unchanged across compared revisions.
4. Inspect the model and compare fit views as described below. A scratch review is
   `dimos real2sim review . draft`. Read reviews/draft/review.json, fit/index.html
   and fit/scores.json. Repair errors and regenerate. Leave scene.usda, source, inventory
   and assumptions in place. If the host will freeze initial, return without writing it.
   Otherwise run `dimos real2sim review . initial`. Hand the workspace to a separate
   conversation with /skill:real2sim-review or `dimos real2sim guide --reviewer`.
   Do not use the reserved audit to tune any revision.

## Establish the coordinate frame

1. Ask what must move, what touches and what needs to stay open if the task
   leaves that unclear. Record assumptions and uncertainties as you go.
2. Keep a different pass or contiguous video interval for later checking.
   Write inclusive decoded frame indices, for example `[[2200, 2449]]`, in
   `reserved.json`. Pick these before extraction. A fixed-lens video with
   parallax works best. For a closed DimOS recording, start with
   `dimos real2sim inspect-walk walk.mcap`. Establish the map frame or the
   actual scan-to-odometry transform and time convention.
3. Run `dimos real2sim prepare walk.mp4 lidar.npy survey --exclude reserved.json`.
   The default preserves the upright resolution. Supply `--calibration rig.json`
   for known camera intrinsics, a sensor rig, anchors or static correspondences.
   Get the schema with `Calibration.model_json_schema()` from
   `dimos.perception.survey.prepare`. Points are XYZ in a metre-scale Z-up
   frame. Coordinates in fit images use half-integer pixel centres.
4. Read `survey/survey.json` for missing frames, alignment alternatives and
   track distances. Run `dimos real2sim inspect survey evidence`. Look through
   the original fit views with the return overlay. Inspect widely separated
   structures, orientation, occlusion and competing yaw solutions. A close
   nearest surface by itself does not establish alignment.
5. When the video and scan share few horizontal surfaces, or the proposal
   is ambiguous, run `dimos real2sim ties survey/capture lidar.npy landmarks`.
   Use `landmarks/index.html` or supply the same `Calibration` in Python.
   Pick three or more non-collinear fixed points, each with a measured
   return and marks in at least three separated fit images. Assign separate
   points to `check`. With raw streams supply the same rig to `ties`.
   Reuse `survey/capture` as the first argument of `prepare` with the exported
   `--calibration calibration.json` and a fresh destination. Review each
   residual. If needed, obtain a capture first with `register --max-size 0`.
   Use `recover` for missing cameras. Re-register for a changed lens.
   If a close camera pass drifts, use a Calibration `arcs` entry (inclusive first
   and last frame indices, plus fit ties within that interval). Check the shared
   correction against fixed landmarks. Never fit a camera to an authored render.
6. Measure independent tags with `dimos real2sim markers survey/capture
   survey/photos.json tags.json --family DICT_4X4_50 --id 4 --id 9`, substituting
   actual IDs and family. Retain every side and rejected observation. A length
   used to set scale cannot check that scale.

For a new project start with `dimos real2sim workspace survey work --views 8`.
Choose the fit panel to suit available time and disk. Enter work and follow the
workspace instructions above. For an existing authored model you can use the tools directly.

## Write the model

Use ordinary Python and OpenUSD or compatible authored assets. Keep the
scene program with its inputs. `dimos real2sim measure survey/points.npy
faces --low X Y Z --high X Y Z --normal 0 0 1` ranks parallel surfaces.
`plane`, `footprint` and `arc` measure a selected patch, plan outline and
round profile. Use `clusters --resolution-m RADIUS` on a crop above a
support to separate loose items. Inspect touching shapes and silhouettes in
several views. Infer hidden structure explicitly and mark it as inferred.

Give every movable object its own named transform, rigid body and complete
mass/inertia frame. Give permanent fixtures, visible shapes and physical
contacts appropriate independent detail. Model openings, side walls,
supports, handles, feet and usable clearances. Use guide-purpose contact
shapes and verify their import. Supply a default prim, metres, Z up and
a `DimosSpawnAPI` mount with a guide volume for a Sim2 launch. Avoid a
room-sized photographic backdrop, a fused scan surface or a solid box
across a real opening. Write a new revision for each significant edit.

## Diagnose and repair

```sh
dimos real2sim compare survey/capture survey/photos.json scene.usda pass01 \
  --lidar survey/points.npy --supports supports.json
dimos real2sim inspect survey shapes --scene scene.usda
dimos real2sim probe scene.usda passage.json probe01.json
```

- In `supports.json` map each task prim to its support prim. Read
  `pass01/scores.json`. Inspect both `objects` and `unexplained`. The latter
  finds missing surfaces, including objects with no authored prim. Use
  `proposals` for complementary views. Click the full-size image for the
  imported owner. Review signed depth, edges and collision outlines together.
  A multi-position scan can project through gaps. If using `--visibility`,
  report both raw and filtered counts. Empty rays are unknown.
- Repair the frame before the object, the silhouette and contacts before
  appearance. Use `fit-pose` for tracked object landmarks on a fixed support,
  or `fit_on_support` from `dimos.perception.survey.alignment` for measured
  surfaces. Save the candidate separately. Recheck all affected views.
- Fit actual materials to the geometry. `bake` projects fit pixels onto a
  measured surface and records coverage. Inspect observed masks. Tile clean
  samples at their measured repeat size. Never bake movable items into
  supports. Check `surface_colors` for each fitted shape. These samples
  include shading. Assign editable Preview Surface materials to solids.
  Use `relight` to fit grouped light powers, then inspect the raw
  full-resolution render, shadows and newly exposed surfaces.
- `probe` sweeps the named free body and checks support after release.
  Test a known failure as well as a success. Keep contacts, uncertainty,
  mass assumptions and the measured result separate. Never trade a failed
  physical check for a better image score.

## Freeze and deliver

```sh
dimos real2sim pack scene.usda room.usdz
dimos real2sim probe room.usdz passage.json release.json
dimos real2sim check-views walk.mp4 survey reserved
dimos real2sim compare reserved/capture reserved/photos.json room.usdz review \
  --check --lidar survey/points.npy --supports supports.json
```

Use `pack --physics measured.usda` to compose an optional stronger USD layer.
Check the returned effective properties. Keep every missed reserved view
in the result. Inspect the exported package after moving it, including
normal Sim2 camera output, contact and reset. Link each finding to the same
`scene_revision`. Report what is measured, inferred, failed or unknown.
If you edit after inspecting reserved data, obtain a fresh independent check.

See `packages/dimos-simulation/docs/usage/real2sim.md` and the separate `examples/real2sim` workbench
recipe for the file formats, controlled failure and standalone simulation replay.
