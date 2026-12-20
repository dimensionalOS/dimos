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


from collections.abc import Iterable, Sequence
from threading import Lock
import time
from typing import TYPE_CHECKING, Any

import mujoco
import numpy as np

from dimos.packages.sim2.modules.view_sensor.world_model import world_model
from dimos.packages.sim2.modules.view_sensor.world_shapes import SHAPES
from dimos.packages.sim2.protocols.drives import usd_with_mjc_servos
from dimos.packages.sim2.protocols.names import resolve, resolved, short_names
from dimos.packages.sim2.protocols.scene import usd_layer
from dimos.packages.sim2.protocols.sim import (
    GRAVITY,
    ODOM_FRAME,
    PEOPLE_BIT,
    REFUSED,
    ROBOT,
    SET_JOINT_STATE,
    TOUCHING_PEOPLE,
    Action,
    CborKeyValueCommand,
    JointCommand,
    SimulatedRobot,
    WorldWriter,
)
from dimos.packages.sim2.protocols.world_msgs.WorldObservations import WorldObservations
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()

_SINGLE_DOF = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


def _xyzw(wxyz: np.ndarray) -> list[float]:
    w, x, y, z = wxyz
    return [float(x), float(y), float(z), float(w)]


class MujocoBackend:
    def __init__(
        self,
        usd: "UsdModel",
        simulated: Iterable[SimulatedRobot] = (),
        *,
        speed: float,
        max_burst_seconds: float,
        resend_tolerance: float,
        fuse_static: bool = True,
        cache_world: bool = True,
    ) -> None:
        simulated = list(simulated)
        self._speed = speed
        self._max_burst_seconds = max_burst_seconds
        self._resend_tolerance = resend_tolerance
        # MuJoCo ignores UsdPhysics drives, so a robot authored with them is respelled as mjc servos.
        self._scene_layer = usd_layer(usd, transform=usd_with_mjc_servos)
        self._robots = {robot.robot_id: robot for robot in simulated}
        # A world not cached writes its shapes for this run alone, removed on close.
        self.model, self.shapes, self._own_shapes = world_model(
            self._scene_layer, simulated, fuse_static=fuse_static, cache=cache_world
        )
        self.data = mujoco.MjData(self.model)
        self._pending: list[Action] = []
        self._lock = Lock()
        self._roots = self._entity_roots()
        self._joints = {name: self._joints_of(name, body) for name, body in self._roots.items()}
        # Each body's free robot (its index in _free), -1 for one no free robot holds: whom a person touches.
        self._free = [
            name for name, robot in self._robots.items() if robot.free and name in self._roots
        ]
        self._robot_of_body = np.full(self.model.nbody, -1)
        for index, name in enumerate(self._free):
            for body in range(self.model.nbody):
                if self._descends(body, self._roots[name]):
                    self._robot_of_body[body] = index
        self._touching: dict[str, dict[str, list[float]]] = {}
        self.world = WorldWriter()
        self._announced = False
        self._sent: dict[str, np.ndarray] = {}
        self._sent_joints: dict[str, np.ndarray] = {}
        self._refusals: list[tuple[str, str]] = []
        # The links (bodies a joint moves) a sensor rides, which the world reports as entities: asked for, and announced.
        self._links_asked: dict[str, int] = {}
        self._links: dict[str, int] = {}
        self._servo_lookup: dict[tuple[str, tuple[str, ...]], tuple[np.ndarray, np.ndarray]] = {}
        # Set on the first step, which rebases.
        self._started: float
        self._rebase = True
        self._reset()

    @property
    def timestep(self) -> float:
        """Wall seconds between steps at this speed."""
        return float(self.model.opt.timestep) / self._speed

    def step(self, hold: bool = False) -> WorldObservations:
        """Catch the world up to real time; held, only its clock runs and nothing in it moves."""
        model, data = self.model, self.data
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
        if rebased:
            # The schedule's time, not the world's: stepping took time, which the next step catches up, so the world's own time would stamp its frames ahead of wall time by that much.
            self.world.rebase((time.monotonic() - self._started) * self._speed)
        return self.frame()

    def apply(self, actions: Sequence[Action]) -> None:
        with self._lock:
            self._pending.extend(actions)

    def snapshot(self) -> dict[str, Any]:
        return self.world.snapshot()

    def frame_on_body(self, frame: str) -> tuple[str, list[float]]:
        """The entity whose body holds tf frame ``frame`` (a body or site) fixed, and where the frame sits on that body (x, y, z, qx, qy, qz, qw): an entity's root, or the link a joint moves it on, which the world then reports as an entity of its own. Read from the model alone, so a stepping world is not read mid-step."""
        model = self.model
        bodies = [model.body(b).name for b in range(model.nbody)]
        sites = [model.site(s).name for s in range(model.nsite)]
        position, quat = np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
        if (name := resolved(bodies, frame)) is not None:
            body = model.body(name).id
        elif (name := resolved(sites, frame)) is not None:
            site = model.site(name).id
            body = int(model.site_bodyid[site])
            position, quat = model.site_pos[site].copy(), model.site_quat[site].copy()
        else:
            raise KeyError(f"no body or site of this world is the frame {frame!r}")
        entities = {root: entity for entity, root in self._roots.items()}
        # Up through the bodies welded to the one carrying it, to an entity's root or the first link a joint moves.
        while body not in entities and model.body_jntnum[body] == 0:
            if body == 0:
                raise KeyError(f"{frame!r} is fixed to the world, on no body that moves")
            moved, turned = np.zeros(3), np.zeros(4)
            mujoco.mju_rotVecQuat(moved, position, model.body_quat[body])
            mujoco.mju_mulQuat(turned, model.body_quat[body], quat)
            position, quat = model.body_pos[body] + moved, turned
            body = int(model.body_parentid[body])
        on_body = [*map(float, position), *_xyzw(quat)]
        if body in entities:
            return entities[body], on_body
        link = model.body(body).name
        if link in self.world.ids and link not in self._links:
            raise ValueError(f"{frame!r} rides {link!r}, which already names another entity")
        with self._lock:
            self._links_asked[link] = body
        return link, on_body

    def close(self) -> None:
        """The world lives in this process; only a shapes file written for this run alone is removed."""
        if self._own_shapes:
            self.shapes.unlink(missing_ok=True)

    def restart_clock(self) -> None:
        """Start counting real time from now, so a wait before the first step costs no sim time."""
        self._rebase = True

    def _reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._hold_initial_pose()
        mujoco.mj_forward(self.model, self.data)

    def _initial_joints(self) -> dict[str, float]:
        from dimos.packages.sim2.protocols.drives import usd_drives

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
            case CborKeyValueCommand(entity, key, value) if key == SET_JOINT_STATE:
                robot, name = entity.rsplit("/", 1)
                joint = self.model.joint(self._joint_name(robot, name))
                position, velocity, *at = value
                now = (self.world.start_ns or 0) / 1e9 + float(self.data.time)
                late = max(now - at[0], 0.0) if at and self.world.start_ns is not None else 0.0
                self.data.qpos[joint.qposadr[0]] = position + velocity * late
                self.data.qvel[joint.dofadr[0]] = velocity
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
        if not self._announced:
            self._announce()
            self._announced = True
        # Body accelerations (cacc), which stepping leaves uncomputed.
        mujoco.mj_rnePostConstraint(model, data)
        for name, body in self._roots.items():
            self._send_body(name, body)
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
                if sent_rows is None or np.abs(sent_rows - rows).max() > self._resend_tolerance:
                    for joint_name, (q, dq, effort) in zip(joint_names, rows, strict=True):
                        world.joint(f"{name}/{joint_name}", q, dq, effort)
                    self._sent_joints[name] = rows
        with self._lock:
            asked = {
                link: body for link, body in self._links_asked.items() if link not in self._links
            }
        for link in asked:
            world.add(link)
        self._links.update(asked)
        for link, body in self._links.items():
            self._send_body(link, body)
        self._report_people_touching()
        for target, reason in self._refusals:
            world.set(target if target in world.ids else "world", REFUSED, {"reason": reason})
        self._refusals.clear()
        return world.end_frame(float(data.time))

    def _report_people_touching(self) -> None:
        """Each free robot's TOUCHING_PEOPLE: the people (a geom of PEOPLE_BIT) in contact with it now, and where each person's body is."""
        model, data = self.model, self.data
        touching: dict[str, dict[str, list[float]]] = {}
        geoms = data.contact.geom[: data.ncon]
        if len(geoms):
            people = (model.geom_contype[geoms] & PEOPLE_BIT) != 0
            robots = self._robot_of_body[model.geom_bodyid[geoms]]
            for side in (0, 1):
                hit = people[:, side] & (robots[:, 1 - side] >= 0)
                for geom, robot in zip(geoms[hit, side], robots[hit, 1 - side], strict=True):
                    body = int(model.geom_bodyid[geom])
                    touching.setdefault(self._free[robot], {})[model.body(body).name] = data.xpos[
                        body
                    ].tolist()
        for name in self._free:
            now, before = touching.get(name, {}), self._touching.get(name, {})
            if now or before:
                self.world.set(name, TOUCHING_PEOPLE, now)
        self._touching = touching

    def _send_body(self, name: str, body: int) -> None:
        """A body's state, sent when it moved or its velocity changed, so the last one sent of a body that stopped is still."""
        data = self.data
        pose = np.array([*data.xpos[body], *_xyzw(data.xquat[body])])
        velocity, acceleration = _motion(self.model, data, body)
        state = np.concatenate([pose, velocity])
        sent = self._sent.get(name)
        # Not np.allclose: its overhead, per entity every step, was a sixth of the physics loop.
        if sent is None or np.abs(sent - state).max() > self._resend_tolerance:
            self.world.body_state(name, pose.tolist(), velocity.tolist(), acceleration.tolist())
            self._sent[name] = state

    def _announce(self) -> None:
        """Name every entity once; a listener that missed it asks the world for ``snapshot()``."""
        world = self.world
        world.add(
            "world",
            backend="mujoco",
            **{SHAPES: str(self.shapes), GRAVITY: self.model.opt.gravity.tolist()},
        )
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
    mujoco.mj_objectAcceleration(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, acceleration, 0)
    return (
        np.concatenate([velocity[3:], velocity[:3]]),
        np.concatenate([acceleration[3:] + model.opt.gravity, acceleration[:3]]),
    )


def _actuator_kind(model: mujoco.MjModel, actuator: int) -> str:
    if model.actuator_biastype[actuator] == mujoco.mjtBias.mjBIAS_NONE:
        return "effort"
    return "position" if model.actuator_biasprm[actuator][1] != 0 else "velocity"
