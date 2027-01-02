# Rebuild a workbench from a video and a range survey

The transferable part of this example is the [Real2Sim workflow](/packages/dimos-real2sim/docs/usage/real2sim.md).
The bench, the loose objects and the camera path belong to this example.
A different site needs its own measurements, scene program and experiments.
For a smaller example without a scan or Blender, try the
[phone-only walkthrough](/packages/dimos-real2sim/python/dimos/real2sim/guides/video.txt).

**What leaves the author’s machine?** Just `workbench.usdz`. It includes an
editable `scene.usda` and the referenced textures. A colleague with
`dimos-real2sim` installed can replay that file using the example scripts.
To change the design, keep the Python source and the loose USD layers too.

## Try it

Install the tools from the checkout root and activate the environment.
The example runs locally and needs a working graphics context for rendering.

```sh
uv sync --locked --package dimos-real2sim --python 3.12
source .venv/bin/activate
```

If you have the handoff’s `inputs` directory, begin here. Use a new
directory for each run.

```sh
# From the root containing examples/ and inputs/
EX="$PWD/examples/real2sim"
sh "$EX/reconstruct.sh" "$PWD/inputs" "$PWD/run"
python "$EX/simulate.py" run/workbench.usdz live --seconds 10
```

| Open | What to look for |
| --- | --- |
| `run/inspection/index.html` | Orbit the survey, select a camera, take a distance and inspect the scene outlines. |
| `run/before/index.html` | Find the offset flask and missing spool. Inspect `run/draft/probe.json` for a hidden lid that blocks insertion. The failed probe is intentional. |
| `run/fit/index.html` | Inspect the repaired asset, select a shape by pixel, compare edges and direct range observations. |
| `run/review/index.html` | Inspect the 12 views reserved before fitting. Check the coverage of the evaluated depths alongside the errors. |
| `live/before.png`, `inside.png`, `after.png` | View a simulated release, then a different arrangement exposing the previous object footprints. |
| `live/simulation.json` | Read the scene revision, initial, landed and final poses, tag detections and frame timings. |

To replay the USDZ in another directory or on another machine, install
`dimos-real2sim` from the same revision and repeat the last command using
just `preview.py`, `exercise.py` and `simulate.py`.
`preview.py` reads the authored preview camera intrinsics and mount from the
USDZ. `simulate.py` steps the imported MuJoCo physics, renders the Filament
camera stream, places free bodies and stops its own renderer worker.

## What is measured, authored and tested?

1. `reconstruct.sh` splits the 30-frame, 1280 × 800 recording before
   recovering the first 18 cameras. Registration uses ranges and image
   evidence. Both printed 100 mm squares are checks. `known.json` illustrates
   an alternative surveyed marker and lens calibration and is unused here.
2. `measure_bench.py` records **site-specific selections** in metres. It
   fits planes, separates loose objects above the support by proximity and
   measures parallel faces, footprints, round profiles and marker
   positions to produce `dimensions.json`. These selections are the
   equivalent of choosing regions in the survey viewer. They presume
   an axis-aligned bench and three separated objects, with the tray widest
   and the bottle taller than the spool. Their positions come from the scan.
   For both round objects the pictures show flat central caps. Fit a plane
   inside half of each measured radius. A high count of returns at one
   height may correspond to the vertical side of a cylinder.
3. `author.py` uses the [installed authoring helpers](/packages/dimos-real2sim/docs/usage/real2sim-authoring.md)
   to write ordinary OpenUSD. The example defines object
   identities, openings, colliders, support relationships, texture
   regions, styles and light groups. Look there for assumptions about
   unseen portions and contact shapes. The initial broken variant and its
   fixes are scripted edits to exercise diagnosis. No automatic object
   recognition or repair is claimed.
4. The tools bake observed material patches, solve light intensities,
   package the repaired scene and compare its rendered image and
   contact geometry with observations. `check-views` localizes the other
   12 images against the fixed fit. Photo reports include raw range
   projections alongside the visibility-selected subset.
5. `exercise.py` measures the imported colliders and drops a loaded tray
   five times from reset. `sensitivity.usda` supplies separate illustrative
   mass, inertia and friction overrides. Compare `run/exercise.json` and
   `run/experiment/exercise.json`. These interventions show how to apply
   future system identification. True physical parameters require
   measured interactions. Direct placements test the scene, without
   evaluating a grasp controller or transfer to a physical robot.

## Generate the inputs independently

The source archive ships the generator in place of binary captures.
Use Blender 5.1.1 with Cycles on CPU and the activated author environment.
Set `BLENDER` to the executable if it is outside your path. This optional
step needs no source assets, model service, office recording or robot.

```sh
G="$PWD/examples/real2sim/reference"
mkdir synthetic
cd synthetic
python "$G/patterns.py"
SCAN=1 "${BLENDER:-blender}" --background --factory-startup --python-exit-code 1 \
    --threads 7 --python "$G/reference.py"
python "$G/movie.py"
cd ..
sh examples/real2sim/reconstruct.sh synthetic/inputs run
python examples/real2sim/exercise.py run/workbench.usdz checked.json \
    --truth synthetic/reference/truth.json
```

`reference/` holds the independent Cycles frames and camera poses. The
generator casts 12 sweeps from a separate trajectory, adds 0.55 mm standard
deviation per coordinate and writes the combined XYZ survey. The video
is H.264 at 4 Hz. Reconstruction reads only `inputs/`. The last evaluation
command reads the answer key **after** packaging. Camera optimization and
image rendering can vary across runs. Compare metric errors and the
behaviour of the same packaged bytes. A new reconstruction may have a
different revision.

### Exercise the raw recording path on a different layout

Repeat the generation commands in a new directory. Add `LAYOUT_SEED=1992225162`
before `SCAN=1` on the Blender line to change the support height, tray size,
object positions, tray orientation and camera path. From the parent of the
new directory (here called `other`), use the same scene program.

```sh
python examples/real2sim/reference/record_sweeps.py other/inputs sweeps
sh examples/real2sim/reconstruct.sh other/inputs run-2 sweeps
python examples/real2sim/exercise.py run-2/workbench.usdz checked-2.json \
    --truth other/reference/truth.json
```

This path supplies fixed camera intrinsics and a two-channel DimOS SQLite
recording. Each return has an offset within the scan. The sensor is offset
and rotated from the odometry child, with an independent 37 ms clock offset.
The recording generator re-expresses the original Blender returns in moving
sensor coordinates. It tests timing, extrinsics and storage. It does not
simulate different visibility along the new coordinate trajectory. Compare
`run-2/survey/points.npy` against `other/inputs/lidar.npy` after the run to
measure deskew error separately from scene reconstruction.

### Reuse a registered video

To adjust calibration or replace the range source without solving the
cameras a second time, prepare the survey in the run directory and pass
the original capture to the remaining steps. Use the same fit split for
every version. The paths in this example start at the kit or checkout root.

```sh
EX=examples/real2sim
dimos real2sim register inputs/walk.mp4 cameras --hz 4 --max-size 0 \
    --exclude inputs/reserved.json
dimos real2sim prepare cameras inputs/lidar.npy revised/survey
sh "$EX/reconstruct.sh" inputs revised --capture cameras
```

For the moving recording above, use `--calibration sweeps/rig.json`
during registration to fix the lens, then supply `sweeps/walk.db` and the
same calibration to `prepare`. You can also use `dimos real2sim ties` to
mark fit and check features and pass that calibration to `prepare`. When
scoring, use `--capture cameras` on `evaluate.py` so it verifies the hashes
of the original registration. The packaging and scoring steps keep the
measured dimensions and the reference answers separate.

### Score the result after authoring

Run this on the complete directory created by the script. `checked.json`
comes from `exercise.py` on a copy of the exact package using the same
platform. Independent builds can legitimately yield different camera poses.

```sh
python examples/real2sim/evaluate.py run synthetic/reference/truth.json \
    checked.json measured.json
```

This example checks the 18/12 split, unchanged fit files, imported metric
geometry, tray yaw, hidden collision, insertion, a changed physics layer,
five repeated loaded releases and replay on the copied file. The 10 mm
and 3° targets belong to this experiment. It also recomputes 8-bit RGB
errors from the comparison images and reports depth with both denominators.
The geometry checks cover the table dimensions and height, tray footprint,
opening, height and floor thickness, both round objects' positions, diameters
and heights, plus the floor. A shortened bottle can still land in the tray.
Score the imported dimensions and the visible surfaces independently.

### Check the visible surfaces independently

For this generated capture, a second evaluator can access the original
Blender geometry **after** the submission. From the directory containing
`run/`, use the same generator seed as above (unset for the first layout).
The first script regenerates the source scene with no rendering, checks its
pose key and casts one ray per rectified pixel. The second compares that
answer key with the delivered scene's rendered depth and shape IDs.

```sh
EX="$PWD/examples/real2sim"
RUN="$PWD/run"
KEY="$PWD/synthetic/reference/truth.json"
mkdir visibility
(
  cd visibility
  python "$EX/reference/patterns.py"
  "${BLENDER:-blender}" --background --factory-startup --python-exit-code 1 \
    --python "$EX/reference/raycast.py" -- "$KEY" "$RUN/reserved/photos.json" rays
)
python "$EX/visible.py" "$RUN" visibility/rays visible.json
```

Set `LAYOUT_SEED` on the Blender invocation for a seeded layout.
The original render camera and geometry supply visibility. Only the pixel
rectification uses the recovered lens. Report intersection over union,
symmetric boundary distance and optical depth per object and full view.
This independent score is available for synthetic evaluation. For a real
site use independently labelled visible outlines and measured depth where
available. Visual judgment and agent independence need separate evidence.

### Open the scene without DimOS

Use a normal OpenUSD reader for `workbench.usdz`. For direct text editing,
extract the archive into a new directory and open `scene.usda` alongside
its relative textures. The example uses explicit visual meshes, named
Preview Surface materials and separate `guide` collision shapes. To edit
geometry permanently, change the authoring program or the loose USD,
update its colliders and recheck the published revision in MuJoCo. An
editor import may drop physics metadata on re-export.

This optional check opens an empty background Blender process, imports the
package, confirms material assignments and moves the bottle 125 mm. It
writes a receipt and leaves the input unchanged.

```sh
"${BLENDER:-blender}" --background --factory-startup --python-exit-code 1 \
    --python examples/real2sim/check_blender.py -- run/workbench.usdz blender.json
```
