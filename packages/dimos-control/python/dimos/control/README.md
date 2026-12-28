# Control Coordinator

Centralized control system for multi-arm robots with per-joint arbitration.

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                   ControlCoordinator                        │
│                                                             │
│  ┌──────────────────────────────────────────────────────┐   │
│  │                    TickLoop (100Hz)                  │   │
│  │                                                      │   │
│  │      READ ──► COMPUTE ──► ARBITRATE ──► WRITE        │   │
│  └──────────────────────────────────────────────────────┘   │
│         │           │           │              │            │
│         ▼           ▼           ▼              ▼            │
│    ┌─────────┐  ┌───────┐  ┌─────────┐   ┌──────────┐       │
│    │ Robot   │  │ Tasks │  │Priority │   │ Command  │       │
│    │readings │  │       │  │ Winners │   │  ports   │       │
│    └─────────┘  └───────┘  └─────────┘   └──────────┘       │
└─────────────────────────────────────────────────────────────┘
         ▲  <robot>_<kind> ports, one set per robot     │
         │                                              ▼
    ┌────────────────────────────────────────────────────────┐
    │   ConnectionModule (one per robot: SDK, CAN, DDS, ...) │
    └────────────────────────────────────────────────────────┘
```

## Quick Start

```bash
# Terminal 1: Run coordinator
dimos run coordinator-mock          # Single 7-DOF mock arm
dimos run coordinator-dual-mock     # Dual arms (7+6 DOF)
dimos run coordinator-xarm7 --xarmconnection.ip 192.168.1.185  # Real arm

# Terminal 2: Open an IPython session attached to the coordinator
dimos shell
```

In the shell, call the coordinator's RPCs through `app`:

```python
app.ControlCoordinator.list_joints()
app.ControlCoordinator.get_joint_positions()
```

## Core Concepts

### Tick Loop
Single deterministic loop at 100Hz:
1. **Read** - Take the latest joint readings of every robot
2. **Compute** - Each task calculates desired output
3. **Arbitrate** - Per-joint, highest priority wins
4. **Write** - Send each robot that has reported its complete command

### Tasks (Controllers)
Tasks are passive controllers called by the coordinator:

```python
class MyController:
    def claim(self) -> ResourceClaim:
        return ResourceClaim(joints={"joint1", "joint2"}, priority=10)

    def compute(self, state: CoordinatorState) -> JointCommandOutput:
        # Your control law here (PID, impedance, etc.)
        return JointCommandOutput(
            joint_names=["joint1", "joint2"],
            positions=[0.5, 0.3],
            mode=ControlMode.POSITION,
        )
```

### Priority & Arbitration
Higher priority always wins. Arbitration happens every tick:

```
traj_arm (priority=10) wants joint1 = 0.5
safety   (priority=100) wants joint1 = 0.0
                              ↓
                    safety wins, traj_arm preempted
```

### Preemption
When a task loses a joint to higher priority, it gets notified:

```python
def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
    self._state = TrajectoryState.PREEMPTED
```

## Files

```
dimos/control/
├── coordinator.py       # Module + RPC interface
├── tick_loop.py         # 100Hz control loop
├── task.py              # ControlTask protocol + types
├── routing.py           # Routing rules + card types
├── connection_source.py # One robot's ports, readings and commands
├── components.py        # Joint-name helpers + type aliases
├── blueprints/          # Pre-configured setups
└── tasks/
    ├── registry.py         # Task-card discovery + lazy factories
    └── trajectory_task/    # Joint trajectory controller
```

## Configuration

Each robot sits behind a `ConnectionModule` (see
`dimos/control/connection/connection_module.py`). The coordinator subclass
names one port per robot and kind, `<robot>_<kind>`, and the blueprint remaps
the connection module's ports onto them. The same `ConnectionConfig` tells the
coordinator the robot's joints, command interfaces and limits. The A-750
(`dimos/robot/manipulators/a750/`) is a small example:

```python skip
from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.a750.config import a750_coordinator_connection
from dimos.robot.manipulators.a750.connection import A750Connection


class A750Coordinator(ControlCoordinator):
    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


my_arm = autoconnect(
    A750Coordinator.blueprint(
        instance_name="ControlCoordinator",
        connections=[a750_coordinator_connection()],
        tasks=[joint_trajectory_task([f"arm/joint{i}" for i in range(1, 7)])],
    ),
    A750Connection.blueprint(),
).remappings([
    (A750Connection, "position_command", "arm_position_command"),
    (A750Coordinator, "arm_joint_state", "joint_state"),
])
```

The serial port is given at run time (`--a750connection.device-path
/dev/ttyACM0`). An xArm's address is given the same way
(`--xarmconnection.ip 192.168.1.185`), or it runs in MuJoCo with
`simulated=True`:

```python
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator

my_xarm = xarm_coordinator("xarm7")
```

## RPC Methods

| Method | Description |
|--------|-------------|
| `list_hardware()` | List the robots driven |
| `list_joints()` | List all joint names |
| `list_tasks()` | List task names |
| `get_joint_positions()` | Get current positions |
| `execute_trajectory(traj)` | Execute through the sole trajectory task |
| `cancel_trajectory()` | Cancel the sole trajectory task |
| `set_estop(estopped)` | Send the robots nothing more and tell every task, or clear that stop |

## Emergency Stop

`set_estop(True)` sends nothing more to any robot. Each robot is then halted
by the deadman of its connection module. `set_estop(False)` clears the stop.

The stop does not pause the tasks. They are still computed each tick, and only
their commands are held back. Each task decides in its own `set_estop` what it
drops and what it resumes on a clear. The trajectory task cancels its trajectory
and refuses new ones. A task without its own `set_estop` goes on as it was: the
path follower takes a path that arrives during the stop, and drives it after
the clear.

In a `dimos run` the stop outlives a restart of the coordinator module, also
one after its worker died. The coordinator keeps the stop as the file
`estop-<instance name>` in the run's log folder, and a coordinator that finds
the file starts stopped. A new run starts clear.

## Operator Hold

`operator_hold` (priority 100) automatically freezes every joint that accepts
position commands at its measured position and waits for a person. Velocity-only
joints are claimed at the same priority and commanded to zero speed, even when
they report positions. `joint_names` optionally restricts both groups.
It is not an e-stop: the e-stop cuts motion; the hold keeps commanding these targets.
Add it with `operator_hold_task()` from
`dimos/control/tasks/operator_hold_task/operator_hold_task.py`.

```python
coordinator.task_invoke("operator_hold", "request", {"route": "manual", "reason": "arm stuck"})
coordinator.task_invoke("operator_hold", "acknowledge")
```

`route` is who asked: `manual`, `failsafe` or `agent`. While on, a running
trajectory is preempted, and a trajectory sent during the hold is accepted
and then aborted by preemption on the next tick, so the arm stays put.
Stopping a running policy is the policy's job, not the coordinator's.
`get_status` answers with an `OperatorHoldStatus` (on, route, reason, start
time, unheld joints, e-stop latched); the task also hands the same status to
whatever `set_status_publisher()` was given, once a second while on, on every
e-stop change and once more on acknowledge. After acknowledge nothing resumes
by itself: the next task to command a joint takes it.

The coordinator's `set_estop(True)` turns the hold on (route `failsafe`,
reason `e-stop`). While stopped the hold commands nothing; after
`set_estop(False)` it holds each joint where it is then, until acknowledged;
acknowledge is refused while the e-stop is latched.

Connection commands outside the model's declared bounds are rejected, not clamped.

## Control Modes

Tasks output commands in one of three modes:

| Mode | Output | Use Case |
|------|--------|----------|
| POSITION | `q` | Trajectory following |
| VELOCITY | `q_dot` | Joystick teleoperation |
| TORQUE | `tau` | Force control, impedance |

## Writing a Custom Task

```python
from dimos.control.task import ControlTask, ResourceClaim, JointCommandOutput, ControlMode

class PIDController:
    def __init__(self, joints: list[str], priority: int = 10):
        self._name = "pid_controller"
        self._claim = ResourceClaim(joints=frozenset(joints), priority=priority)
        self._joints = joints
        self.Kp, self.Ki, self.Kd = 10.0, 0.1, 1.0
        self._integral = [0.0] * len(joints)
        self._last_error = [0.0] * len(joints)
        self.target = [0.0] * len(joints)

    @property
    def name(self) -> str:
        return self._name

    def claim(self) -> ResourceClaim:
        return self._claim

    def is_active(self) -> bool:
        return True

    def compute(self, state) -> JointCommandOutput:
        positions = [state.joints.joint_positions[j] for j in self._joints]
        error = [t - p for t, p in zip(self.target, positions)]

        # PID
        self._integral = [i + e * state.dt for i, e in zip(self._integral, error)]
        derivative = [(e - le) / state.dt for e, le in zip(error, self._last_error)]
        output = [self.Kp*e + self.Ki*i + self.Kd*d
                  for e, i, d in zip(error, self._integral, derivative)]
        self._last_error = error

        return JointCommandOutput(
            joint_names=self._joints,
            positions=output,
            mode=ControlMode.POSITION,
        )

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        pass  # Handle preemption
```

## Connection wire and Twist inputs

Shared `ConnectionModule` declarations describe named control resources and their
supported interfaces. Commands and actuator-state feedback use `JointState` on
independent `position_command` / `velocity_command` and `joint_state` ports.
For a mobile base, `<robot>/base_forward`, `<robot>/base_lateral`, and
`<robot>/base_turn` are velocity-only **BODY-frame** action axes, not odometry
x/y/yaw coordinates. Native measured body rates may be published as velocity-only
`JointState` feedback for these resources; leave positions empty, never fabricate
positions or combine body rates with world positions under the same joint names.
This is actuator-state feedback, not pose telemetry.

Pose/world x/y/yaw and pose/twist telemetry belong on an independent `Odometry`
stream. Ordinary body velocity control does not require odometry or measured yaw.
`ConnectionSource` and the coordinator do not interpret base axes, Twist, yaw, or
odometry and perform no frame conversion. Existing startup/readiness contracts
are unchanged: a velocity-only joint-state reading can establish actuator readiness.
Do not wire optional pose telemetry as a required control reading.
`PlanarBaseDefinition` / `RobotModel.with_planar_base` still describe geometric
x/y/yaw position coordinates for planning and limits; they do not define body
velocity as the derivative of odometry q. Control-only axis declarations must be
explicit and must not be used as a world-pose kinematic model.

For a body-frame Twist input, explicitly configure its consuming task:

```python
TaskConfig(
    name="drive", type="twist_velocity",
    joint_names=["r1pro/base_forward", "r1pro/base_lateral", "r1pro/base_turn"],
    params={"axes": ["linear.x", "linear.y", "angular.z"]},
)
```

`TwistVelocityTask` simply maps configured components in joint order, in the
same declared frame. Neither joint names nor hardware type imply a mapping.
There is no `yaw_joint` parameter or implicit rotation. World-frame-consuming
controllers must explicitly use transform helpers at their own boundary; the
default body action path must not make a body→world→body round trip.
Timeout emits zero without refreshing the input receipt clock, and E-stop clears
intent so only fresh post-clear input can restart motion.
Like `JointVelocityTask`, ordinary `stop()` only deactivates output; it does not
latch input rejection or discard intent. New input reactivates the stream, and
`start()` can resume an unexpired command. Use `clear()` to discard cached intent;
E-stop is the latched stop.
The coordinator subscribes only to task-card inputs and forwards raw messages.

## Task Cards

Each task type ships a manifest at `dimos/control/tasks/<task>/_registry.py`.
`tasks/registry.py` discovers these without importing the tasks, so heavy deps
(Pinocchio, ONNX Runtime) load only when a task is actually created.

```python
TASK_FACTORIES = {"trajectory": "dimos.control.tasks.trajectory_task.trajectory_task:create_task"}
TASK_CONSUMES = {"trajectory": {"joint_command": ("on_joint_command", "claim_overlap")}}
TASK_EXPOSES = {"trajectory": ["execute", "cancel", "get_state", "get_status"]}
```

`TASK_CONSUMES` maps a coordinator input to `(handler, routing rule)`. The
handler gets the raw message; the coordinator only routes.

`TASK_EXPOSES` lists what `task_invoke` may call. The method's own signature is
the argument schema, so `task_invoke` binds kwargs against it and a typo raises
back to the caller. `describe_task()` reports those signatures live.

The registry finds a task by its folder below `dimos/control/tasks/`, in every installed
package. So a package can bring tasks of its own. The IK tasks (`cartesian_ik`,
`eef_twist`, `teleop_ik`) belong to `dimos-manipulation` and the G1's policy (`g1_groot_wbc`)
to `dimos-unitree`. The [package table](/docs/development/packages.md#the-packages) names the
owner. Without that package the registry does not know the task.

### Routing rules

| Rule | Delivers when | Used by |
|------|---------------|---------|
| `claim_overlap` | the message names a joint the task currently claims | `joint_command` |
| `broadcast` | always, to every task on the port | `teleop_buttons`, `gripper_command` |
| `direct` | always, but the port is meant for one task (a second logs a warning) | `path`, `speed`, `cartesian_command`, `ee_twist_command` |

Addressing is topology: which task gets a message is decided by which port it
reads (wired once at startup), never by message content. Multi-instance
deployments give each instance its own port via `stream_bind`.

## Deployment I/O

`ControlCoordinator` declares the shared streams (`joint_command`,
`twist_command`, `teleop_buttons`, `gripper_command`). Per-instance inputs —
`cartesian_command`, `ee_twist_command` — are deployment I/O: a deployment
subclasses the coordinator and annotates one port per consuming task instance:

`gripper_command` carries a normalized `Float32` opening: `0.0` is fully
closed and `1.0` is fully open. Input devices translate buttons and triggers
to this scale before publishing.

```python
class _ArmCoordinator(ControlCoordinator):
    cartesian_command: In[PoseStamped]

blueprint = _ArmCoordinator.blueprint(
    instance_name="ControlCoordinator",  # RPC clients look the coordinator up by class name
)
```

Card-bound ports are checked against the live instance at startup, not the
registry, since a subclass can declare ports the registry never sees. A missing
port fails `add_task()` with the annotation to add, before any route registers.

`TaskConfig.stream_bind` remaps a card input per instance, so two tasks of the
same type can read different ports (task-level remapping, ROS sense). The
dual-arm teleop coordinator declares `left_cartesian` / `right_cartesian` and
binds each arm's `teleop_ik` task to its side:

```python
TaskConfig(name="teleop_xarm", type="teleop_ik",
           stream_bind={"cartesian_command": "left_cartesian"})
```

## Joint State Views

`coordinator_joint_state` carries every joint, `frame_id="coordinator"`, with
canonical `{robot}/{joint}` names sampled once per tick, so it lines up with the
commands sent on that tick (`publish_joint_state`, on by default). That is the
*control* view. `coordinator_joint_command` carries the positions tasks
commanded on each tick, for recording.
Connection modules (`GO2Connection`, `G1WholeBodyConnection`) publish canonical
named `joint_state` readings at the device's own rate. Vendor names, ordering,
and body/world conversions belong inside those concrete connections. The
coordinator does not republish their per-robot view.

Choose by what the consumer is, not by how many robots the deployment has.

Consumers that capture or model whatever is present read the aggregate:
`CollectionModule`, `WorldBeliefRecorder`, `ManipulationModule`.

Consumers about one named robot read that robot's stream: `scripts/g1_replay.py`
reads `/g1/joints`, and the Go2 controller blueprints pin the connection's
`joint_state` to `/coordinator/joint_state` for existing observers.

The G1 replay script follows the same transport settings as the coordinator.
Use the same `DIMOS_TRANSPORT` in both processes (default `zenoh`, or `lcm`)
and the same `DIMOS_DOMAIN_ID` (or run both from the same workspace directory).

### Unitree connection boundary

The G1 and Go2 coordinator blueprints declare connection models and per-joint
command interfaces, not shared transport adapters. G1 accepts named
`position_command` messages and reports all 29 model joints plus `imu`. The
concrete DDS connection owns motor order, configured PD gains, CRC,
firmware-reported mode, and damping-first stiffness soft-start. GR00T supplies
its trained gains to that connection; the task reads its explicitly selected
`g1/imu` sensor from `CoordinatorState`. No task selects another robot's IMU.

G1 command silence requests damping, not torque disable. Module teardown also
retains the firmware safe-stop packet before closing DDS. SDK stop sentinels
are internal firmware values, never ordinary joint position targets. Feedback
silence is not hidden by republishing cached DDS samples with fresh timestamps.

Go2's velocity-only control resources are `go2/base_forward`,
`go2/base_lateral`, and `go2/base_turn`. Commands map directly to the vendor's
body Twist, without a cached yaw gate. The backend exposes measured
`PoseStamped` odometry, not native base rates (lowstate carries IMU/motors/battery).
The concrete connection estimates average body rates from successive valid
source-timestamped poses. It publishes those rates without positions on
`joint_state`, and pose plus estimated body twist on independent
`odometry: Out[Odometry]`. The first pose and invalid/nonpositive/too-large
intervals cannot produce a rate measurement. WebRTC pose stamps are preserved,
not replaced by callback receipt time.

The existing `odom: Out[PoseStamped]` port remains for navigation consumers.
Holonomic and RPP follower cards consume `odometry` separately from the action
resources. Their control laws already convert world path goals using measured
pose and produce body velocities; no second output rotation is performed.
The camera, lidar, replay/simulation backends, body-Twist RPC/stream, and sport
skills remain available. The canonical command path retains the connection
deadman and rejects commands after stop without replaying a target.
