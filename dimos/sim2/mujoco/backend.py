# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


from collections.abc import Callable, Iterable, Mapping, Sequence
from fnmatch import fnmatchcase
import math
from threading import Lock
import time
from typing import TYPE_CHECKING, Any

from dimos_lcm.world_msgs import WorldObservations
import mujoco
import numpy as np

from dimos.sim2.contacts import CONTACT_STATE
from dimos.sim2.mujoco.drives import usd_with_mjc_servos
from dimos.sim2.mujoco.names import resolve, resolved, short_names
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import usd_layer
from dimos.sim2.sim import (
    ODOM_FRAME,
    REFUSED,
    ROBOT,
    Action,
    CborKeyValueCommand,
    JointCommand,
    SimulatedRobot,
    WorldWriter,
)
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()

_SINGLE_DOF = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
_MOVED = 1e-6


# Where to write the world before it is stepped, when set (off by default: a dump of a scene is 150 MB).
def _xyzw(wxyz: np.ndarray) -> list[float]:
    w, x, y, z = wxyz
    return [float(x), float(y), float(z), float(w)]


class MujocoBackend:
    def __init__(
        self,
        usd: "UsdModel",
        simulated: Iterable[SimulatedRobot] = (),
        speed: float = 1.0,
        max_burst_seconds: float = 0.01,
        *,
        object_contact_rates: Mapping[str, float] | None = None,
    ) -> None:
        simulated = list(simulated)
        self._speed = speed
        self._max_burst_seconds = max_burst_seconds
        self.usd = usd.usd
        # MuJoCo ignores UsdPhysics drives, so a robot authored with them is respelled as mjc servos.
        self._scene_layer = usd_layer(usd, transform=usd_with_mjc_servos)
        self._robots = {robot.robot_id: robot for robot in simulated}
        spec = compile_world(self._scene_layer, simulated)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._pending: list[Action] = []
        self._lock = Lock()
        self._roots = self._entity_roots()
        self._joints = {name: self._joints_of(name, body) for name, body in self._roots.items()}
        self.world = WorldWriter()
        self._announced = False
        self._sent: dict[str, np.ndarray] = {}
        self._sent_joints: dict[str, np.ndarray] = {}
        self._refusals: list[tuple[str, str]] = []
        self._servo_lookup: dict[tuple[str, tuple[str, ...]], tuple[np.ndarray, np.ndarray]] = {}
        self._started = time.monotonic()
        self._wall_clock_offset_ns = 0
        self._rebase = True
        self._contact_rates = {
            r.robot_id: r.contact_rate_hz for r in simulated if r.contact_rate_hz > 0
        }
        # Resolve scene groups once. A change of layout may change the
        # population. A typo or an ambiguous rate must still fail at startup.
        objects = self._roots.keys() - self._robots.keys()
        for pattern, rate in (object_contact_rates or {}).items():
            names = sorted(name for name in objects if fnmatchcase(name, pattern))
            if not names:
                raise ValueError(
                    f"Expected a movable scene object for contact observations: {pattern!r}"
                )
            if not math.isfinite(rate) or not 0 < rate <= 1 / self.model.opt.timestep:
                raise ValueError(f"Invalid contact sampling rate for {pattern!r}: {rate}")
            for name in names:
                if name in self._contact_rates:
                    raise ValueError(f"Overlapping contact rate selectors for {name!r}")
                self._contact_rates[name] = rate
        self._contact_next = dict.fromkeys(self._contact_rates, 0.0)
        self._contact_data = mujoco.MjData(self.model) if self._contact_next else None
        self._body_names = (
            [self.model.body(i).name for i in range(self.model.nbody)] if self._contact_next else []
        )
        # Ownership is compiled once, not rediscovered for every contact/tick.
        self._contact_owner = (
            {
                body: frozenset(
                    robot_id
                    for robot_id in self._contact_next
                    if self._descends(body, self._roots[robot_id])
                )
                for body in range(self.model.nbody)
            }
            if self._contact_next
            else {}
        )
        self._reset()

    @property
    def timestep(self) -> float:
        """Wall seconds between steps at this speed."""
        return float(self.model.opt.timestep) / self._speed

    def step(
        self, actions: Sequence[Action] = (), hold: bool = False
    ) -> tuple[float, WorldObservations]:
        """Catch the world up to real time; held, only its clock runs and nothing in it moves."""
        model, data = self.model, self.data
        if actions:
            self.apply(actions)
        self._apply_pending()
        # A world that waited or dropped time to catch up stamps its frames on wall time again.
        rebased = self._rebase
        if self._rebase:
            self._started = time.monotonic() - data.time / self._speed
            self._rebase = False
        max_steps = max(1, int(self._max_burst_seconds / model.opt.timestep))
        steps = int(
            ((time.monotonic() - self._started) * self._speed - data.time) / model.opt.timestep
        )
        if steps > max_steps:
            self._started += (steps - max_steps) * model.opt.timestep / self._speed
            steps = max_steps
            rebased = True
        if hold:
            data.time += steps * model.opt.timestep
        else:
            for _ in range(steps):
                mujoco.mj_step(model, data)
        wall_clock_offset_ns = time.time_ns() - time.monotonic_ns()
        if rebased:
            self.world.rebase(float(data.time))
        elif self.world.start_ns is not None:
            # Physics follows monotonic time. Track wall-clock corrections separately so
            # sensor stamps stay in the current epoch without hiding physics/delivery lag.
            self.world.start_ns += wall_clock_offset_ns - self._wall_clock_offset_ns
        self._wall_clock_offset_ns = wall_clock_offset_ns
        return float(data.time), self.frame()

    def apply(self, actions: Sequence[Action]) -> None:
        with self._lock:
            self._pending.extend(actions)

    def advance(
        self,
        steps: int,
        actions: Sequence[Action] = (),
        *,
        on_substep: Callable[[float, mujoco.MjData], None] | None = None,
    ) -> float:
        """Advance isolated physics by exactly ``steps``, independent of wall time.

        Offline evaluators own this call; do not interleave it with the live
        ``step`` loop. Actions take effect before integration and derived body
        poses are refreshed to the returned state.

        For force diagnostics, on_substep receives the interval start and
        the borrowed solver data immediately after each mj_step. Positions
        and time have advanced. Copy the solved forces before returning.
        Observers must never change the state or run an extra mj_forward.
        """
        if steps < 0:
            raise ValueError("steps must be non-negative")
        self.apply(actions)
        self._apply_pending()
        for _ in range(steps):
            start = self.data.time
            mujoco.mj_step(self.model, self.data)
            if on_substep is not None:
                on_substep(float(start), self.data)
        mujoco.mj_forward(self.model, self.data)
        return float(self.data.time)

    def snapshot(self) -> dict[str, Any]:
        return self.world.snapshot()

    def close(self) -> None:
        """Nothing to release: the world lives in this process."""

    def restart_clock(self) -> None:
        """Start counting real time from now, so a wait before the first step costs no sim time."""
        self._rebase = True

    def _reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._contact_next = dict.fromkeys(self._contact_next, 0.0)
        self._hold_initial_pose()
        mujoco.mj_forward(self.model, self.data)

    def _initial_joints(self) -> dict[str, float]:
        from dimos.sim2.mujoco.drives import usd_drives

        initial = {}
        for robot in self._robots.values():
            drives = usd_drives(robot.model.usd, robot.model.asset_root)
            for joint, (_kp, _kd, target) in drives.items():
                initial[f"{robot.robot_id}/{joint}"] = target
        return initial

    def _hold_initial_pose(self) -> None:
        names = [self.model.joint(i).name for i in range(self.model.njnt)]
        for wanted, value in self._initial_joints().items():
            found = resolved(names, wanted)
            if found is None:
                continue
            joint = self.model.joint(found)
            self.data.qpos[joint.qposadr[0]] = value
            self.data.ctrl[self.model.actuator_trnid[:, 0] == joint.id] = value

    def _apply_pending(self) -> None:
        with self._lock:
            pending, self._pending = self._pending, []
        for action in pending:
            try:
                self._apply(action)
            except (KeyError, ValueError) as error:
                self._refusals.append(
                    (getattr(action, "entity", "world"), f"{type(action).__name__}: {error}")
                )
        if pending:
            mujoco.mj_forward(self.model, self.data)

    def _apply(self, action: Action) -> None:
        match action:
            case JointCommand():
                self._command_joints(action)
            case CborKeyValueCommand(entity, key, value):
                self.world.set(entity, key, value)

    def _command_joints(self, command: JointCommand) -> None:
        if command.kp is not None or command.kd is not None:
            self._command_motors(command)
            return
        model = self.model
        given = {
            "position": command.position,
            "velocity": command.velocity,
            "effort": command.effort,
        }
        for index, name in enumerate(command.names):
            joint = model.joint(self._joint_name(command.entity, name))
            for actuator in np.flatnonzero(model.actuator_trnid[:, 0] == joint.id):
                kind = _actuator_kind(model, int(actuator))
                values = given[kind]
                if values is None:
                    raise ValueError(f"{name}'s actuator takes {kind}, which the command lacks")
                self.data.ctrl[actuator] = values[index]

    def _command_motors(self, command: JointCommand) -> None:
        model = self.model
        actuators, of = self._servos(command.entity, command.names)
        zeros = np.zeros(len(command.names))

        def given(values: tuple[float, ...] | None) -> np.ndarray:
            every = zeros if values is None else np.asarray(values, dtype=np.float64)
            return np.asarray(every[of])

        kp, kd = given(command.kp), given(command.kd)
        feedforward = kd * given(command.velocity) + given(command.effort)
        gain = np.where(kp > 0, kp, 1.0)
        model.actuator_gainprm[actuators, 0] = gain
        model.actuator_biasprm[actuators, 1] = -kp
        model.actuator_biasprm[actuators, 2] = -kd
        self.data.ctrl[actuators] = np.where(
            kp > 0, given(command.position) + feedforward / gain, feedforward
        )

    def _servos(self, entity: str, names: tuple[str, ...]) -> tuple[np.ndarray, np.ndarray]:
        """The servo actuators driving these joints, and which of them each drives: found once per entity and joint list, as a policy sends the same one every tick."""
        if (entity, names) not in self._servo_lookup:
            model, actuators, of = self.model, [], []
            for index, name in enumerate(names):
                joint = model.joint(self._joint_name(entity, name))
                for actuator in np.flatnonzero(model.actuator_trnid[:, 0] == joint.id):
                    if model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_AFFINE:
                        raise ValueError(
                            f"{name}'s actuator is not a servo, so it cannot take gains"
                        )
                    actuators.append(int(actuator))
                    of.append(index)
            self._servo_lookup[(entity, names)] = (np.array(actuators, int), np.array(of, int))
        return self._servo_lookup[(entity, names)]

    def _joint_name(self, entity: str, name: str) -> str:
        return f"{entity}/{name}" if entity in self._robots else name

    def _entity_roots(self) -> dict[str, int]:
        model = self.model
        bodies = [model.body(body).name for body in range(model.nbody)]
        # A root link is its prim path (toy/Geometry/base); the world names it under its robot (dog/base).
        roots = {
            robot_id: model.body(resolve(bodies, f"{robot_id}/{r.model.root_link}")).id
            for robot_id, r in self._robots.items()
        }
        robot_roots = set(roots.values())
        # The mount body a robot hangs off (freed, so jointed) is the robot's, not an object that would shorten to the robot's own name.
        holders = {int(model.body_rootid[body]) for body in robot_roots}
        jointed = set(model.body_rootid[model.jnt_bodyid])
        objects = [
            body
            for body in range(1, model.nbody)
            if model.body_parentid[body] == 0
            and body not in robot_roots
            and body not in holders
            and body in jointed
        ]
        names = [model.body(body).name or f"body{body}" for body in objects]
        short = short_names(names)
        for body, name in zip(objects, names, strict=True):
            # And never let an object take a robot's name, whatever it is called.
            if short[name] not in roots:
                roots[short[name]] = body
        return roots

    def frame(self) -> WorldObservations:
        world, data, model = self.world, self.data, self.model
        contact_due = {
            name for name, when in self._contact_next.items() if data.time + 1e-9 >= when
        }
        if contact_due:
            # mj_step leaves derived poses/contacts at its pre-integration state.
            # Refresh a reusable scratch copy: observing contacts must not
            # alter the plant's solver warmstart or integration state.
            assert self._contact_data is not None
            mujoco.mj_copyData(self._contact_data, model, data)
            mujoco.mj_forward(model, self._contact_data)
            if world.start_ns is None:
                world.rebase(float(data.time))
        if not self._announced:
            self._announce()
            self._announced = True
        # Body accelerations (cacc), which stepping leaves uncomputed.
        mujoco.mj_rnePostConstraint(model, data)  # type: ignore[attr-defined]
        for name, body in self._roots.items():
            pose = np.array([*data.xpos[body], *_xyzw(data.xquat[body])])
            velocity, acceleration = _motion(model, data, body)
            # A body is sent when it moved or its velocity changed, so the last one sent of a body that stopped is still.
            state = np.concatenate([pose, velocity])
            sent = self._sent.get(name)
            if sent is None or not _close(sent, state):
                world.body_state(name, pose.tolist(), velocity.tolist(), acceleration.tolist())
                self._sent[name] = state
            joints, joint_names = self._joints[name]
            if joints:
                rows = np.column_stack(
                    [
                        data.qpos[model.jnt_qposadr[joints]],
                        data.qvel[model.jnt_dofadr[joints]],
                        data.qfrc_actuator[model.jnt_dofadr[joints]],
                    ]
                )
                sent_rows = self._sent_joints.get(name)
                if sent_rows is None or not _close(sent_rows, rows):
                    for joint_name, (q, dq, effort) in zip(joint_names, rows, strict=True):
                        world.joint(f"{name}/{joint_name}", q, dq, effort)
                    self._sent_joints[name] = rows
        if contact_due:
            self._publish_contacts(contact_due)
        for target, reason in self._refusals:
            world.set(target if target in world.ids else "world", REFUSED, {"reason": reason})
        self._refusals.clear()
        return world.end_frame(float(data.time))

    def _publish_contacts(self, due: set[str]) -> None:
        """Only requested entity contacts, over the existing typed world frame."""
        model, data, world = self.model, self._contact_data, self.world
        assert data is not None
        found: dict[str, list[dict[str, Any]]] = {name: [] for name in due}
        force = np.zeros(6)
        for index in range(data.ncon):
            contact = data.contact[index]
            if contact.efc_address < 0:
                continue
            a, b = (int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2))
            owners = {
                owner for body in (a, b) for owner in self._contact_owner[body] if owner in due
            }
            if not owners:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            sample = {
                "body_a": self._body_names[a],
                "body_b": self._body_names[b],
                "point": contact.pos.tolist(),
                "normal_on_b": contact.frame[:3].tolist(),
                "normal_force_n": max(0.0, float(force[0])),
            }
            for owner in owners:
                found[owner].append(sample)
        assert world.start_ns is not None
        stamp = (world.start_ns + round(float(data.time) * 1e9)) / 1e9
        for name in due:
            body = self._roots[name]
            velocity, _ = _motion(model, data, body)
            world.set(
                name,
                CONTACT_STATE,
                {
                    "ts": stamp,
                    "entity": name,
                    "backend": "mujoco",
                    "pose": [*data.xpos[body].tolist(), *_xyzw(data.xquat[body])],
                    "velocity": velocity.tolist(),
                    "contacts": found[name],
                },
            )
            self._contact_next[name] = float(data.time) + 1 / self._contact_rates[name]

    def _announce(self) -> None:
        """Name every entity once; a listener that missed it asks the world for ``snapshot()``."""
        world = self.world
        world.add("world", backend="mujoco")
        for name in self._roots:
            robot = self._robots.get(name)
            announced: dict[str, bool | str] = {} if robot is None else {ROBOT: True}
            if robot is not None and robot.odom_frame is not None:
                announced[ODOM_FRAME] = robot.odom_frame
            world.add(name, **announced)
            for joint_name in self._joints[name][1]:
                world.add(f"{name}/{joint_name}")

    def _joints_of(self, name: str, body: int) -> tuple[list[int], list[str]]:
        """The single-dof joints in this body's subtree, not its kinematic tree, whose root is the scene frame the robot hangs off."""
        model = self.model
        joints = [
            j
            for j in range(model.njnt)
            if self._descends(int(model.jnt_bodyid[j]), body)
            and int(model.jnt_type[j]) in _SINGLE_DOF
        ]
        prefix = f"{name}/" if name in self._robots else ""
        return joints, [model.joint(j).name.removeprefix(prefix) for j in joints]

    def _descends(self, body: int, ancestor: int) -> bool:
        parents = self.model.body_parentid
        while body > 0:
            if body == ancestor:
                return True
            body = int(parents[body])
        return body == ancestor


def _motion(model: mujoco.MjModel, data: mujoco.MjData, body: int) -> tuple[np.ndarray, np.ndarray]:
    """The body's velocity and acceleration at its origin, linear then angular, world axes; acceleration without gravity."""
    velocity, acceleration = np.zeros(6), np.zeros(6)
    # Both come angular then linear; MuJoCo's linear acceleration carries gravity's reaction, as an accelerometer's does.
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0)
    mujoco.mj_objectAcceleration(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, acceleration, 0)  # type: ignore[attr-defined]
    return (
        np.concatenate([velocity[3:], velocity[:3]]),
        np.concatenate([acceleration[3:] + model.opt.gravity, acceleration[:3]]),
    )


def _close(a: np.ndarray, b: np.ndarray) -> bool:
    # Not np.allclose: its overhead, per entity every step, was a sixth of the physics loop.
    return a.shape == b.shape and bool((np.abs(a - b) <= _MOVED).all())


def _actuator_kind(model: mujoco.MjModel, actuator: int) -> str:
    if model.actuator_biastype[actuator] == mujoco.mjtBias.mjBIAS_NONE:
        return "effort"
    return "position" if model.actuator_biasprm[actuator][1] != 0 else "velocity"
