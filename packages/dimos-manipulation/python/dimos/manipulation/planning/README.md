# Manipulation Planning Stack

Motion planning for robotic manipulators. The stack separates geometric path
planning from conversion to an executable timed trajectory.

## Quick Start

```bash
# 1. Verify manipulation dependencies with mock hardware:
dimos run lite6-planner-coordinator --choice arm=mock

# Plan for the mobile, bimanual R1 Pro with fake hardware:
dimos run r1pro-planar-preview

# 2. Keyboard teleop with mock arm (single command):
dimos run keyboard-teleop-xarm7 --choice arm=mock

# 3. SDK and RPCs in the generic Python shell:
dimos run lite6-planner-coordinator --choice arm=mock  # terminal 1
dimos shell                                            # terminal 2
```

In the shell, import the SDK and reuse the connected `app`:

```python skip
from dimos.manipulation.sdk import Arm

arm = Arm.from_app(app)
arm.joints()
arm.pose()
help(arm)
```

Use `arm.` followed by Tab for completion and `arm.move_linear?` for method help.
The [manipulation guide](/packages/dimos-manipulation/docs/capabilities/manipulation/python_api.md) covers
manual motion and explicit planning, preview, and execution through `arm.rpc`.

For offline xArm6 planning, run `dimos run xarm6-planner-coordinator --choice arm=mock`.

For a real xArm7, xArm6, or Lite6, use `xarm7-planner-coordinator`,
`xarm6-planner-coordinator`, or `lite6-planner-coordinator` with
`--xarmconnection.ip <arm-ip>` (or set `XARMCONNECTION__IP`); without
hardware, pass `--choice arm=mock` explicitly. For the xArm7 MuJoCo scene, run
`dimos --simulation run xarm7-planner-coordinator`.

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    ManipulationModule                       │
│       (RPC interface, state machine, one robot model)       │
└─────────────────────────────────────────────────────────────┘
                              │
┌─────────────────────────────────────────────────────────────┐
│                  MotionBackend Protocol                     │
│     RoboPlanBackend or DrakeBackend, chosen at startup:     │
│   model, joint state, obstacles, IK, planning and timing    │
└─────────────────────────────────────────────────────────────┘
                              │
┌─────────────────────────────────────────────────────────────┐
│              Backend-Agnostic Components                    │
│  ┌──────────────────┐  ┌─────────────────────────────┐     │
│  │ RRTConnectPlanner│  │ JacobianIK                  │     │
│  │ (rrt_planner.py) │  │ (iterative & differential) │     │
│  └──────────────────┘  └─────────────────────────────┘     │
│              Uses only WorldSpec interface                  │
└─────────────────────────────────────────────────────────────┘
                              │
┌─────────────────────────────────────────────────────────────┐
│                    WorldSpec Protocol                       │
│  Context management, collision checking, FK, Jacobian       │
└─────────────────────────────────────────────────────────────┘
                              │
┌─────────────────────────────────────────────────────────────┐
│               Backend-Specific Implementations              │
│  ┌──────────────────┐  ┌─────────────────────────────┐     │
│  │ DrakeWorld       │  │ DrakeOptimizationIK         │     │
│  │ (physics/viz)    │  │ (nonlinear IK)              │     │
│  └──────────────────┘  └─────────────────────────────┘     │
└─────────────────────────────────────────────────────────────┘
```

## Using ManipulationModule

Deploy `ManipulationModule.blueprint(...)` alongside a `ControlCoordinator` so its input streams and trajectory execution connect:

```python skip
import time

from dimos.core.coordination.blueprints import autoconnect
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.common.mock import coordinator_mock
from dimos.robot.manipulators.xarm.config import xarm_model

joints = [f"arm/joint{joint_index}" for joint_index in range(1, 8)]
config = RobotModelConfig(
    model=xarm_model("xarm7", gripper=None, robot="arm").with_default_joint_acceleration_limit(2.0),
    base_pose=PoseStamped(position=Vector3(), orientation=Quaternion()),
    joint_names=joints,
    base_link="link_base",
    planning_groups=[
        PlanningGroupDefinition(
            name="arm",
            joint_names=tuple(joints),
            base_link="link_base",
            tip_link="link7",
        )
    ],
    auto_convert_meshes=True,
)

blueprint = autoconnect(
    ManipulationModule.blueprint(
        model=config,
        planning_timeout=10.0,
        visualization={"backend": "viser"},  # or "none"
        world_backend="drake",                # RoboPlan is the default
        planner={"backend": "rrt_connect"},    # Drake's only planner, used when omitted
        trajectory_parametrization={"backend": "simple_trapezoid"},
        kinematics={"backend": "drake_optimization"}, # Or "jacobian" / "pink"
    ),
    coordinator_mock,
)

if __name__ == "__main__":
    coordinator = blueprint.build()
    try:
        module = coordinator.get_instance(ManipulationModule)
        while module.get_state().groups["arm"].joints is None:
            time.sleep(0.05)
        planned = module.plan_to_joints(
            {"arm": JointState(position=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])}
        )
        if planned.succeeded and planned.plan is not None:
            print(module.execute(plan_id=planned.plan.plan_id))
    finally:
        coordinator.stop()
```

## Planar Mobile Bases

Represent a floor-constrained mobile base as three ordinary one-coordinate
joints prepended to the robot's existing URDF: prismatic `x`, prismatic `y`,
then revolute `yaw`. This keeps the model portable across Drake, RoboPlan,
Pinocchio/Pink, and Viser without relying on backend-specific floating-joint
representations.

```python skip
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.robot.assets.model import PlanarBaseDefinition, RobotModel

base = PlanarBaseDefinition(
    velocity_limits=(1.0, 1.0, 2.0),
    acceleration_limits=(2.0, 2.0, 4.0),
)
model = RobotModel.from_file("/path/to/robot.urdf").with_planar_base(base)
all_joints = [*base.joint_names, *arm_joint_names]

config = RobotModelConfig(
    model=model,
    joint_names=all_joints,
    base_link=base.root_link,
    planning_groups=[
        PlanningGroupDefinition(
            name="mobile_arm",
            joint_names=tuple(all_joints),
            base_link=base.root_link,
            tip_link="tool0",
        )
    ],
)
```

`x` and `y` use meters; `yaw` uses radians. `base_pose`
remains the static world placement of the generated root, including the robot's
floor height. Include all three generated joint names in
`RobotModelConfig.joint_names`; individual planning groups opt into mobile-base
motion by including those names.

The R1 Pro blueprint exposes disjoint `left_arm`, `right_arm`, `torso`, and
`moving_base` groups. In Viser, select an arm plus `torso` and `moving_base` to
give the arm a Cartesian goal while allowing the waist and planar base to
participate as auxiliary IK degrees of freedom. Select both arms for a bimanual
goal; RoboPlan composes the selected groups automatically.

A plan that moves the planar base executes when the module config maps a
coordinator task name to the model's base joints in `trajectory_tasks`. That task
has type `planar_base_trajectory` and claims the base's three velocity joints. The plan's
base columns go to that task and the rest to the joint trajectory task, both driven by the coordinator's tick clock. A
failure on either side cancels the other, because collision checking only covers
the simultaneous motion the plan describes. The base joints take speeds and report
no position, so both the task and the module read the base pose from an
`odometry` stream; the module fills the model's generated base joints from it. Without a base
task, `execute()` still rejects a plan containing a generated base joint, and
arm-only trajectories from the same model remain executable.

## Path-to-Trajectory Lifecycle

A joint-space planner normally returns an untimed geometric path. Before DimOS
accepts a `GeneratedPlan`, the one trajectory-parametrization backend selected
at startup converts that path into a timed `JointTrajectory`. DimOS then
validates joint ordering, dimensions, finite values, strictly increasing time,
and start and goal preservation. Each backend is responsible for generating
motion within the velocity and acceleration limits it receives. A failure
leaves no executable plan cached.

When `trajectory_parametrization` is omitted, the world selects the matching
default: `RoboPlanWorld` uses `roboplan_toppra`, while `DrakeWorld` uses
`simple_trapezoid`. An explicit backend always overrides that default.

`ManipulationModule` hands every plan to one `MotionBackend`, which owns the
world, IK solver, planner and parametrizer. The module only supplies the
selected planning groups, start and goal, and next-plan speed, and gets back a
finished `GeneratedPlan`.

A planner may instead return a trajectory that already contains timestamps and
velocities. That result is already on the trajectory side of the boundary, so
DimOS skips parametrization, preserves its timing, and applies the same
canonical structural validation. This is not fallback: a failure of the
selected parametrizer never invokes another backend.

Preview and execution both consume the accepted stored trajectory. The same
canonical joint names and ordering flow through planning, visualization, and
coordinator execution without renaming, splitting, or retiming.

When Viser is enabled, its **Next plan speed** slider selects a runtime
reduction from `0.05` to `1.0`. The value multiplies the configured velocity
and acceleration scales for the next plan. It does not modify the currently
accepted plan: move the slider, then press **Plan** again. Joint-space paths
apply the value during trajectory parametrization; Viser Cartesian requests
pass it to the native planner before that planner produces timestamps.

## Trajectory Parametrization

The compatibility backend retains the existing segmented trapezoidal behavior:

```python skip
ManipulationModuleConfig(
    trajectory_parametrization={
        "backend": "simple_trapezoid",
        "velocity_scale": 1.0,
        "acceleration_scale": 1.0,
        "points_per_segment": 50,
    },
)
```

RoboPlan TOPP-RA produces continuous timing across a geometric path:

```python skip
ManipulationModuleConfig(
    world_backend="roboplan",
    trajectory_parametrization={
        "backend": "roboplan_toppra",
        "output_period": 0.01,
        "velocity_scale": 0.8,
        "acceleration_scale": 0.8,
    },
)
```

DimOS uses zero-deviation linear fitting so parametrization changes timing,
not the collision-checked geometric path.

`roboplan_toppra` needs `world_backend="roboplan"`: it reuses the finalized
`RoboPlanWorld` model and planning groups. Selecting it with another world
fails during startup.
DimOS pins RoboPlan `0.8.0` for this integration.

For every selected movable joint, the materialized URDF must provide a finite,
positive velocity and acceleration limit. Standard URDF has no acceleration
attribute, so a robot asset can explicitly fill missing values before planning:

```python
model = RobotModel.from_file(urdf_path).with_default_joint_acceleration_limit(2.0)
```

This default is applied while materializing the robot description. Every
backend then consumes the same compiled per-coordinate limits.

```xml
<limit
  lower="-3.14"
  upper="3.14"
  effort="100"
  velocity="2.0"
  acceleration="4.0"
/>
```

Missing or invalid limits fail model preparation with the affected joint
named, before any backend is created.

## RobotModelConfig Fields

| Field | Description |
|-------|-------------|
| `model` | Lazy portable robot model |
| `base_pose` | PoseStamped for robot base in world frame |
| `joint_names` | Canonical joint names in the model |
| `base_link` | Base link name |
| `planning_groups` | Named planning subsets with canonical joints and frames |

Position and velocity limits come from the materialized URDF. Missing
acceleration limits must be supplied explicitly on `RobotModel` as shown
above.

## Components

### Planners (Backend-Agnostic)

| Planner | Description |
|---------|-------------|
| `RRTConnectPlanner` | Bi-directional RRT-Connect (fast, reliable) |

### IK Solvers

| Solver | Type | Description |
|--------|------|-------------|
| `JacobianIK` | Backend-agnostic | Iterative damped least-squares |
| `DrakeOptimizationIK` | Drake-specific | Full nonlinear optimization |
| `PinkIK` | Pinocchio/Pink | Local differential IK with task QP composition |

`PinkIK` is selectable with `kinematics={"backend": "pink"}` or the CLI override
`--kinematics.backend=pink`. Pink tuning fields are nested
under the same config, for example
`--kinematics.max-iterations=100`. The core dependencies include the PyPI package `pin-pink`
(import name `pink`) and a `qpsolvers` backend (`proxqp`). Pink is
local/differential rather than global IK, so it can converge to local minima;
collision checks remain enforced by the planning world before a candidate is
accepted.

### World Backends

| Backend | Description |
|---------|-------------|
| `DrakeWorld` | Drake model, collision scene, and kinematics |
| `RoboPlanWorld` | RoboPlan model, collision scene, native planner, and TOPP-RA support |

## Blueprints

| Blueprint | Description |
|-----------|-------------|
| `lite6-planner-coordinator` | Lite6 planner with coordinator, requires an arm IP or `--choice arm=mock` |
| `xarm7-planner-coordinator` | Real xArm7 (arm IP), mock (`--choice arm=mock`), or MuJoCo (`--simulation mujoco`) |
| `xarm6-planner-coordinator` | Pass an arm IP for hardware or `--choice arm=mock` for a mock run |
| `dual-xarm6-planner-coordinator` | Dual XArm 6-DOF with mock coordinator hardware |
| `r1pro-planar-preview` | R1 Pro planar base, torso, and both arms with fake hardware |
| `xarm-perception-sim` | XArm 7-DOF simulation perception stack |

## Directory Structure

```
planning/
├── spec/                    # Protocols, configs, enums and models
├── factory.py               # create_motion_backend, create_world, create_kinematics, create_planner
├── backends/                # MotionBackend: RoboPlanBackend, DrakeBackend
├── world/
│   └── drake_world.py       # DrakeWorld implementation
├── kinematics/
│   ├── jacobian_ik.py       # Backend-agnostic Jacobian IK
│   ├── drake_optimization_ik.py  # Drake nonlinear IK
│   └── pink_ik.py           # Pink differential IK
├── planners/
│   └── rrt_planner.py       # RRTConnectPlanner
├── monitor/                 # WorldMonitor (live state sync)
└── trajectory_generator/    # Time-parameterized trajectories
```

## Obstacle Types

| Type | Dimensions |
|------|------------|
| `BOX` | (width, height, depth) |
| `SPHERE` | (radius,) |
| `CYLINDER` | (radius, height) |
| `MESH` | mesh_path |

## Supported Robots

| Robot | DOF |
|-------|-----|
| `piper` | 6 |
| `xarm6` | 6 |
| `xarm7` | 7 |

## Testing

```bash
# Unit tests (fast, no Drake)
pytest packages/dimos-manipulation/python/dimos/manipulation/test_manipulation_unit.py -v

# Integration tests (requires Drake, marked self_hosted)
pytest -m self_hosted packages/dimos-manipulation/python/dimos/manipulation/test_manipulation_module.py -v
```
