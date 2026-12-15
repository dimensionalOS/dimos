# Reconstruct a workspace from a phone walkthrough

Use this offline prototype to recover visible rectangular surfaces, inspect
the fit and prepare a Sim2 scene for a transfer between two fixed worktops.
An engineer and the DimOS agent use the same local files and commands.
A captured robot walk, depth sensor, hosted model and network service are
unnecessary. Keep the original media and generated files outside Git.

## Recover and refine the draft

Use the locked environment on Python 3.12. Choose fresh paths for each
attempt so failed fits and previous results stay inspectable.

```sh
uv sync --locked --extra scene-video --extra sim --python 3.12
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
mount = SurveyedRoom.mounts.spawn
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
