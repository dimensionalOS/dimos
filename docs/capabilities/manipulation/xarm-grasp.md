# xArm Grasping

Two blueprints, differing only in which grasp provider they compose. Both carry
the control coordinator, the wrist camera, localize and
pick-and-place; both run on the real arm by default and switch to the MuJoCo
room scene with `--simulation`:

| Blueprint | Grasps |
|---|---|
| `xarm-grasp` | one top-down heuristic grasp, score 1.0 |
| `xarm-grasp-graspgenx` | up to 100 ranked learned grasps |

```bash
dimos run xarm-grasp-graspgenx --xarmconnection.ip 192.168.1.x  # hardware
dimos run xarm-grasp-graspgenx --simulation mujoco               # the room scene
```

On hardware the arm is driven through `XArmConnection` and needs its address, from the flag above or `XARMCONNECTION__IP`. With `--simulation` everything runs in MuJoCo.
`xarm6-grasp` and `xarm6-grasp-graspgenx` are the same stack on an xArm6, on hardware only; its wrist-camera mount reuses the xArm7's calibration.
`xarm-grasp-agent` and `xarm-grasp-graspgenx-agent` add an MCP agent over the
top; drive those with `dimos agent-send "..."`.

GraspGenX requires Linux x86_64, a CUDA 12.8-compatible GPU, and `uv >=0.9.25`.
The first launch prepares its isolated Python 3.12 environment and downloads the
checkpoints. Runtime sources come from the development checkout or the shared
repository clone used by installed dimOS.

To show the MuJoCo window with Rerun disabled:

```bash
MUJOCO_GL=glfw dimos --viewer none run xarm-grasp-graspgenx \
  --simulation mujoco --headless false
```

In another terminal, use `dimos shell` and follow [Driving it](#driving-it) to scan
objects and request grasps. See the [isolated-runtime development guide](/dimos/experimental/isolated_python/README.md#runtime-development)
for test and type-check commands.

What differs between the arm and the sim is decided at import time: the arm's
connection, the base pose, the camera (RealSense plus its mount edge, versus the
MuJoCo wrist camera), and the home pose.

The manipulation viewer is on viser at `http://127.0.0.1:8095`. To watch the
MuJoCo scene itself, add `--headless false` with `MUJOCO_GL=glfw`. On a host
where `/dev/dri` must be hidden from Mesa, run inside the team's existing
`/dev/dri`-masked mount namespace:

```bash
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=true MESA_LOADER_DRIVER_OVERRIDE=llvmpipe \
  dimos --viewer none run xarm-grasp --simulation mujoco
```

## Voxel map obstacles

The wrist camera feeds a live voxel map that the planner treats as one octree
obstacle, so trajectories avoid whatever has actually been seen rather than only
the registered objects:

```
camera pointcloud
  -> UrdfManager                   drops robot surface returns using RoboPlan
  -> RayTracingVoxelMap             accumulates occupied cells in the world frame
  -> PointCloudBoxFilter            leaves out the cells inside named boxes
  -> ManipulationModule.voxel_map   rebuilt as the "mapping/voxel-map" obstacle
```

The blueprint adds this chain with `manipulation_mapping()` from
`dimos/robot/manipulators/common/blueprints.py`. `XARM_GRASP_VOXEL_SIZE` is
shared by the mapper and planner octree so their cells line up. The blueprint
enables the camera's `pointcloud` output, which is off by default on both the
RealSense and MuJoCo camera. The self filter drops a whole cloud if its full
joint state or sensor/base TF is missing at capture time.

Because the target object is itself mapped geometry, a collision-checked plan
into it can only ever be rejected. The pregrasp-to-grasp leg and the retreat are
therefore straight-line `move_linear` servos with collision checking off; only
the approach to the pregrasp pose is a checked plan.

For that checked approach, and for every plan made while the object is held,
`PickAndPlaceModule` asks `PointCloudBoxFilter.set_box` to leave out the cells
in a box around the target's point cloud, grown by `target_clearance` (3 cm on
each side, which also covers the table cells under it). Once the jaws have
closed on the object, the same box is set again on the tool tip's TF frame, so
it moves with the gripper: the wrist camera keeps mapping whatever the gripper
holds. Each change re-sends the last map at once. The box is cleared when the
pick ends without holding anything, or once the arm has backed away after a
release. Neighbouring objects stay obstacles: a pregrasp that would sweep the
gripper into the object next to the target is still refused, with
`IK failed: COLLISION` as the reason.

## Seeing the proposals

The viser scene draws the ranked proposals as pose glyphs: an approach axis with
the closing axis across it, coloured best-green through worst-orange so the
ordering reads at a glance, with the top three drawn thicker and labelled with
their score. Only the leading twenty are drawn, because a hundred glyphs bury
the ranking they exist to show. `manipulation.grasp-proposals` in the Scene panel
toggles them.

The markers are pose indicators, not a gripper: what they promise is where a
grasp points and in what order the generator ranked it. To see what the arm will
actually do with one, watch the plan preview.

## The scene

The scene is an enclosed 2.6 m by 3.0 m room. The xArm is bolted to the world
origin. Unlike the `xarm7` scene, this scene has no 12 cm pedestal, so the planning
model overrides `base_pose` to match. The 38 cm by 60 cm desk is in front of the
arm, with its work surface at `z=0.13 m`. Six household targets sit on it:

| Object | Body position `(x, y, z)` m | Collision width across jaws | Collision size |
|---|---:|---:|---:|
| Dark blue bottle | `(0.57, 0.21, 0.13)` | 7.5 cm | 7.5 × 7.5 × 22.0 cm |
| Gray can | `(0.57, 0.00, 0.13)` | 6.6 cm | 6.6 × 6.6 × 12.2 cm |
| Red cup | `(0.57, -0.21, 0.13)` | 9.2 cm | 9.2 × 9.2 × 10.0 cm |
| Green tape roll | `(0.36, 0.21, 0.13)` | 9.5 cm | 9.5 × 9.5 × 3.5 cm |
| Blue marker | `(0.36, 0.00, 0.13)` | 3.2 cm | 14.0 × 3.2 × 3.2 cm |
| Brown box | `(0.36, -0.21, 0.13)` | 10.0 cm | 14.0 × 10.0 × 7.5 cm |

The canonical positions and geometry live in `scene.xml` of the `xarm_grasp_sim` dataset.
The visual meshes were cooked from the `dimos_office` scene package. Primitive
geometry is used for contact. The table lists those contact dimensions, with
the smaller horizontal dimension as the closing width for box shapes. Some
targets exceed the gripper's 88.9 mm opening, so use the gray can as the
designated pick smoke target. The blueprint starts the arm at an elevated,
collision-free top-down scan pose covering the table. The gripper can partially
occlude the front row, so fitting the targets in the camera frame does not
guarantee that they can all be localized.

Detectors label these synthetic renders unreliably, so match objects by position,
not label. A visible point-cloud centroid can differ from the body origin in the
table, particularly in height.

## Driving it

In a second terminal, connect to the running blueprint:

```bash
dimos shell
```

`ManipulationLocalize` is `PerceptionLocalize` that keeps the objects it found, for
picks. It embeds the wrist camera's feed into memory and finds objects in it. It
verifies an object from two or more camera positions, so look at the table from a
second arm pose before asking. Wait until `state()` reads ready:

```python skip
import time

from dimos.manipulation.sdk import Arm
from dimos.robot.manipulators.xarm.blueprints.grasp import XARM_GRASP_PROMPTS

localize = app.ManipulationLocalize
print(localize.state())
Arm.from_app(app).move_linear(dy=0.08)  # a second camera pose, 8 cm to the side
time.sleep(2.0)  # let the second view reach memory
print(localize.localize(",".join(XARM_GRASP_PROMPTS), -30.0, 30.0))
```

`scan` returns the same answer as data, one entry per verified instance: `id`,
`label`, `position`, `size`, `score`, `views` and `seen_s_ago`. The six scene
objects are not an expected scan count. The default OWLv2 configuration requires
a score of at least 0.40 and two distinct camera positions per instance. Low
confidence or a single view can leave a visible object out of the answer.
To pick, hand `pick_object`
an `id`, or a label only one object has. Choose the target by where it actually is
rather than by name:

```python skip
objects = localize.scan(XARM_GRASP_PROMPTS, window_s=30.0)
for obj in objects:
    print(obj["id"], obj["label"], obj["position"], "score", obj["score"], "views", obj["views"])
```

If the can is missing, inspect the `verification '<label>'` lines in the blueprint
log for scores and view counts. Capture additional views with the can visible,
keeping both camera poses inside the requested time window, then scan again.
Do not proceed with the pick until the can is verified. A missing target is a
perception failure even though fewer than six results is valid.

```python skip
# The can sits at roughly (0.57, 0.00). Require a unique verified target there.
can_candidates = [
    obj for obj in objects
    if abs(obj["position"][0] - 0.57) < 0.05 and abs(obj["position"][1]) < 0.05
]
assert len(can_candidates) == 1, "Expected one verified can near (0.57, 0.00); inspect the scan before picking"
pick = app.PickAndPlaceModule.pick_object(can_candidates[0]["id"])
print(pick)

app.PickAndPlaceModule.place_at(0.45, -0.25, 0.25)
```

`find_surface` measures the table from the same memory: each flat surface's height,
size, heading and tilt in any tf frame. `surfaces` returns the same as data:

```python skip
print(localize.find_surface(frame="link_base"))
table = localize.surfaces(frame="link_base")[0]
print(table["height"], table["tilt_deg"], table["size"])
```

`add_surface` gives the planner the surface the arm works on, such as the table, as one
flat box the size of its measured outline, 5 cm wider on each side, and cuts its voxel
map cells, so grasps reach the real surface. Call it once after looking over the whole
surface, since a part the camera has not seen is left out; `clear_surface` removes it:

```python skip
print(localize.add_surface(start=-30.0, duration=30.0))
```

Picking with the arm directly, without `PickAndPlaceModule`, three planner calls keep the
object out of the voxel map. The gripper itself never enters it (`XARM_GRIPPER_MAP_CUT`).
While it is held, the planner carries the object as a box on the tool tip, so a move that
would sweep it through the map or a surface is refused:

```python skip
box = localize.object_box("<object_id>")    # its box, down to the surface it stands on
app.ManipulationModule.ignore_object(box)   # before the approach
# ... plan to the grasp, close the gripper ...
app.ManipulationModule.hold_object(box)     # it rides on link_tcp: out of the map, in the planner
localize.forget("<object_id>")              # it is no longer where it was seen
# ... move, place, open the gripper, move up off it ...
app.ManipulationModule.release_object()     # the camera maps it where it now is
```

On a robot with several gripper arms, name the arm: `hold_object(box, "<planning_group>")`
and `release_object("<planning_group>")`. Release after moving up off the object. The held box starts 1 cm above the surface, so
setting the object down onto anything in the map needs `check_collision=False` for the
last descent. A grasp generator sees only what the camera saw,
from above mostly the top face, so check a grasp's height against the surface it stands on.

`pick_object` generates the grasps itself, so there is no separate grasp call.
It opens the gripper, plans to the pregrasp, servos in, closes, verifies, and
retreats; with a learned provider it walks the ranked candidates until one is
reachable, and the result metadata carries the winning rank, its score and the
candidate count. To inspect grasps without moving the arm, call `propose_grasps`
on the provider directly:

```python skip
cloud = localize.get_pointcloud("<object_id>")
candidates = app.GraspGenXModule.propose_grasps(cloud)   # HeuristicGraspModule in the base blueprint
print(len(candidates.candidates), [c.score for c in candidates.candidates[:5]])
```

The prompt set includes a `green ring` fallback because the tape loses
its category silhouette in the wrist camera's top-down view.

A failed grasp knocks free-body targets out of place, and `MujocoSimModule.reset()`
does not respawn them. Restart the blueprint between pick attempts that need a
pristine scene.

The xArm blueprint uses `UrdfManager`'s self filter (its `self_filter` option, on by
default; its joint tf off, since `ManipulationModule` owns those frames), which delegates
geometry loading, kinematics, mimic joints and Narrowphase surface classification to RoboPlan. dimOS matches
joint state and TF to the capture timestamp, preserves point fields, and drops
unaligned captures. The xArm blueprint filters only the arm using a model without
the gripper. Gripper points may enter the map; separate gripper control and grasp
evaluation do not remove them. Planning and control retain their existing models.

Filtering removes robot surface returns before voxel fusion. There is no solid
volume sampling or historical robot clear mask; clearing is the mapper's ordinary
ray tracing. This does not promise to erase every previously accumulated robot
voxel, especially where later rays do not reach.
