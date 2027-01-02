# Copyright 2026-2027 Dimensional Inc.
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

"""MuJoCo compilation and dynamics for live and stepped worlds.

Loads the composed USD through MuJoCo's native importer. Native indices are bound
once. Fixed bodies remain addressable by USD prim paths, including
massless sensor frames.
"""

from collections.abc import Callable, Iterable, Mapping, Sequence
import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.backend.mujoco.calibration import apply_values
from dimos.sim2.physics.backend.mujoco.drives import usd_drives
from dimos.sim2.physics.backend.mujoco.mounts import Mounts
from dimos.sim2.physics.backend.mujoco.world import build_scene
from dimos.sim2.physics.interface import capture
from dimos.sim2.projection import JointTargets, interfaces
from dimos.sim2.state import (
    ANGULAR_ACCELERATION,
    ANGULAR_VELOCITY,
    BODY_WIDTH,
    LINEAR_ACCELERATION,
    LINEAR_VELOCITY,
    ORIENTATION,
    POSITION,
    Rows,
    body_state,
    entity_id,
)
from dimos.sim2.utils.devices import SimulatedRobot, validate
from dimos.sysid.calibration import Calibration, Value


class MujocoBackend:
    """One plant for SimModule and isolated, explicitly stepped evaluation.

    A running stack calls load and step only on the SimModule owner. Evaluation
    passes the composed scene to construction and advances fixed solver steps.
    """

    def __init__(
        self,
        scene: UsdModel | None = None,
        simulated: Iterable[SimulatedRobot] = (),
        *,
        object_contact_rates: Mapping[str, float] | None = None,
        calibration: Mapping[str, Calibration] | None = None,
    ) -> None:
        self.calibration = dict(calibration or {})
        self.applied: dict[str, tuple[Value, ...]] = {}
        self._mounted: Mounts | None = None
        self._devices: list[SimulatedRobot] = []
        self._object_rates: Mapping[str, float] = {}
        self._offline = scene is not None
        self.wall_origin_ns: int | None = None
        self._last_frame: WorldState | None = None
        if scene is not None:
            self._sequence = 0
            self.configure_mounts(list(simulated), object_contact_rates or {})
            self.load(scene, 2_000_000)

    def calibration_revision(self, mount: str) -> int:
        """Pin a device independently of its placement. The empty key binds the whole scene."""
        if not mount:
            return self._revision if self._offline else scene_revision(self._scene)
        devices = {device.robot_id: device.model for device in self._devices}
        return scene_revision(devices[mount])

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None:
        validate(devices)
        self._devices = devices
        self._object_rates = object_contact_rates

    @property
    def timestep(self) -> float:
        return float(self.model.opt.timestep)

    def _compile_model(self, spec: mujoco.MjSpec) -> mujoco.MjModel:
        """Compile the resident scene. A streaming backend can retain the base spec here."""
        return spec.compile()

    def load(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float] = (0, 0, -9.81)
    ) -> None:
        self._scene = scene
        if self._offline:
            self._revision = scene_revision(scene)
        self.usd = scene.usd
        body_frames: dict[str, str] = {}
        spec = build_scene(
            scene,
            None if self._offline else dt_ns,
            gravity_world=gravity_world,
            simulated=self._devices,
            body_frames=body_frames,
        )
        self.model = self._compile_model(spec)
        self.data = mujoco.MjData(self.model)
        self.applied.clear()
        assigned: set[tuple[str, str]] = set()
        for mount, profile in self.calibration.items():
            if profile.model_revision != self.calibration_revision(mount):
                raise ValueError(f"Calibration for {profile.unit} belongs to a different model")
            applied = apply_values(self.model, self.data, profile.values, mount)
            for entry in applied:
                key = (entry.target, entry.property)
                if key in assigned:
                    raise ValueError(f"Overlapping calibrations for {key}")
                assigned.add(key)
            self.applied[mount] = applied
        root = scene.source_path.parent if scene.source_path else None

        self.body_ids = tuple(
            body_frames.get(name, name)
            for name in (self.model.body(i).name or f"body{i}" for i in range(1, self.model.nbody))
        )
        self.joint_ids = tuple(
            self.model.joint(i).name
            for i in range(self.model.njnt)
            if self.model.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE
        )
        if self._devices or self._object_rates or self._offline:
            self._mounted = Mounts(
                self.model, self._devices, self._object_rates, self.joint_ids, self.body_ids
            )
        if self._devices and self._mounted is not None:
            self._initial = self._mounted.initial
        else:
            self._initial = {n: values[2] for n, values in usd_drives(scene.usd, root).items()}
        # An actuator name need not match its driven joint (in particular, mounted grippers).
        self._drives = {
            self.model.joint(int(self.model.actuator_trnid[i, 0])).name: i
            for i in range(self.model.nactuator)
            if self.model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
        }
        self.driven_joint_ids = tuple(self._drives)
        self._drive_names = {entity_id(name): name for name in self.driven_joint_ids}
        self.root_ids = tuple(
            self.body_ids[int(self.model.jnt_bodyid[i]) - 1]
            for i in range(self.model.njnt)
            if self.model.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE
        )
        self._selection: tuple[str, ...] | None = None
        self._gain = self.model.actuator_gainprm.copy()
        self._bias = self.model.actuator_biasprm.copy()
        self.reset()

    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[CborCommand]
    ) -> None:
        """Validate before mutation. This backend implements joint targets only."""
        if cbor_commands:
            command = cbor_commands[0]
            raise ValueError(f"unsupported CBOR command: {command.key}")
        if not joint_commands:
            return
        names: list[str] = []
        native: dict[int, float] = {}
        motors: dict[int, tuple[float, float, float]] = {}
        for command in joint_commands:
            name = self._drive_names.get(command.joint_id)
            if name is None:
                raise ValueError(f"not a driven joint: {command.joint_id}")
            aid = self._drives[name]
            if aid in native or aid in motors:
                raise ValueError(f"duplicate joint target: {name}")
            names.append(name)
            if math.isnan(command.kp) and math.isnan(command.kd):
                # A bare position or velocity uses the authored servo gains.
                targets = (command.position, command.velocity, command.effort)
                if sum(not math.isnan(value) for value in targets) != 1:
                    raise ValueError("native actuators require one interface per command")
                kind = self._native_kind(aid)
                if kind != "effort" and not math.isnan(command.effort):
                    # An effort-only target replaces the authored PD law.
                    motors[aid] = self._motor_target(name, aid, command)
                    continue
                value = getattr(command, kind)
                if not math.isfinite(value):
                    raise ValueError(f"{name} requires a finite {kind} target")
                ctrl = self.model.actuator_ctrladr[aid]
                if self.model.actuator_ctrllimited[ctrl]:
                    low, high = self.model.actuator_ctrlrange[ctrl]
                    if not low <= value <= high:
                        raise ValueError(f"target outside actuator limits: {name}")
                native[aid] = value
            else:
                motors[aid] = self._motor_target(name, aid, command)

        # Only commit after all joints, including native targets, have been validated.
        for aid, value in native.items():
            self.model.actuator_gainprm[aid] = self._gain[aid]
            self.model.actuator_biasprm[aid] = self._bias[aid]
            self.data.ctrl[self.model.actuator_ctrladr[aid]] = value
        if motors:
            ids = list(motors)
            kp, kd, control = np.asarray(list(motors.values())).T
            # USD-native servos may constrain position controls. Preserve their units.
            position_controls = self.model.actuator_ctrllimited[ids] | bool(self._devices)
            gain = np.where((kp > 0) & position_controls, kp, 1.0)
            self.model.actuator_gainprm[ids] = 0
            self.model.actuator_gainprm[ids, 0] = gain
            self.model.actuator_biasprm[ids] = 0
            self.model.actuator_biasprm[ids, 1] = -kp
            self.model.actuator_biasprm[ids, 2] = -kd
            self.data.ctrl[self.model.actuator_ctrladr[ids]] = control / gain
        if self._mounted is not None:
            self._mounted.commanded(names)

    def _motor_target(
        self, name: str, aid: int, command: JointCommand
    ) -> tuple[float, float, float]:
        """Resolve omitted terms of a joint's PD law before changing any actuator."""
        kp = 0.0 if math.isnan(command.kp) else command.kp
        kd = 0.0 if math.isnan(command.kd) else command.kd
        position = 0.0 if not kp and math.isnan(command.position) else command.position
        velocity = 0.0 if math.isnan(command.velocity) else command.velocity
        effort = 0.0 if math.isnan(command.effort) else command.effort
        if min(kp, kd) < 0 or not all(map(math.isfinite, (kp, kd, position, velocity, effort))):
            raise ValueError("targets must be finite with nonnegative gains")
        if (kp or kd) and self.model.actuator_biastype[aid] != mujoco.mjtBias.mjBIAS_AFFINE:
            raise ValueError(f"{name} has no position servo")
        joint = self.model.joint(name)
        if kp and self.model.jnt_limited[joint.id]:
            bounded = np.clip(position, *joint.range)
            # USD degrees -> URDF radians -> decimal text can round a
            # boundary slightly beyond the native importer's limit.
            if abs(position - bounded) > 1e-10:
                raise ValueError(f"target outside joint limits: {name}")
            position = bounded
        if self.model.actuator_forcelimited[aid] and kp == kd == 0:
            low, high = self.model.actuator_forcerange[aid]
            if not low <= effort <= high:
                raise ValueError(f"effort outside limits: {name}")
        return kp, kd, kp * position + kd * velocity + effort

    def _native_kind(self, aid: int) -> str:
        if self.model.actuator_biastype[aid] == mujoco.mjtBias.mjBIAS_NONE:
            return "effort"
        return "position" if self._bias[aid, 1] != 0 else "velocity"

    def hold(self, joints: tuple[str, ...]) -> None:
        aids = [self._drives[name] for name in joints]
        for name, aid in zip(joints, aids, strict=True):
            self.model.actuator_gainprm[aid] = self._gain[aid]
            self.model.actuator_biasprm[aid] = self._bias[aid]
            self.data.ctrl[self.model.actuator_ctrladr[aid]] = (
                self.data.qpos[self.model.joint(name).qposadr[0]]
                if self._native_kind(aid) == "position"
                else 0.0
            )

        mujoco.mj_forward(self.model, self.data)

    def _integrate(self) -> None:
        """One solver step, shared by live simulation and offline rollouts."""
        if self._mounted is not None and self._mounted.held:
            # Policy-driven free bases need fresh initial IMU + encoders before the first write.
            self.data.time += self.timestep
            return
        mujoco.mj_step(self.model, self.data)

    def step(self) -> None:
        self._integrate()
        # mj_step leaves derived positions/sensors at the previous integration boundary.
        # Refresh for coherent pose, joint and accelerometer samples at the new time.
        mujoco.mj_forward(self.model, self.data)

    def read_bodies(self) -> list[BodyState]:
        """Capture detached poses and kinematic motion at the same step."""
        data = self.data
        # World-welded bodies have zero physical twist and acceleration, even
        # under gravity. Keep their poses and rows, skip two native calls per
        # fixed body. An offset sensor welded to a moving link still moves.
        values = np.zeros((len(self.body_ids), BODY_WIDTH))
        values[:, POSITION] = data.xpos[1:]
        values[:, ORIENTATION] = data.xquat[1:, (1, 2, 3, 0)]
        # A held model is static until its first command, even in free space.
        if self._mounted is None or not self._mounted.held:
            self._body_motion(values)
        return [body_state(path, row) for path, row in zip(self.body_ids, values, strict=True)]

    def _body_motion(self, values: Rows) -> None:
        model, data = self.model, self.data
        mujoco.mj_rnePostConstraint(model, data)
        moving = np.flatnonzero(model.body_weldid[1:])
        velocity, acceleration = np.empty(6), np.empty(6)
        for index in moving.tolist():
            body = index + 1
            row = values[index]
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0)
            mujoco.mj_objectAcceleration(
                model, data, mujoco.mjtObj.mjOBJ_XBODY, body, acceleration, 0
            )
            row[LINEAR_VELOCITY], row[ANGULAR_VELOCITY] = velocity[3:], velocity[:3]
            row[LINEAR_ACCELERATION], row[ANGULAR_ACCELERATION] = acceleration[3:], acceleration[:3]
        # MuJoCo reports gravity-subtracted acceleration. Export physical acceleration.
        values[moving, LINEAR_ACCELERATION] += model.opt.gravity

    def read_joints(self, joint_ids: tuple[str, ...]) -> list[JointState]:
        if joint_ids != self._selection:
            if not set(joint_ids) <= set(self.joint_ids):
                raise ValueError("only scalar joint coordinates are supported")
            ids = np.asarray([self.model.joint(n).id for n in joint_ids], dtype=int)
            self._q, self._v = self.model.jnt_qposadr[ids], self.model.jnt_dofadr[ids]
            self._selection = joint_ids
            self._joint_entities = tuple(map(entity_id, joint_ids))
        return [
            JointState(entity_id=identity, position=q, velocity=dq, effort=effort)
            for identity, q, dq, effort in zip(
                self._joint_entities,
                self.data.qpos[self._q].tolist(),
                self.data.qvel[self._v].tolist(),
                self.data.qfrc_actuator[self._v].tolist(),
                strict=True,
            )
        ]

    def read_cbor_observations(self, acquired_at_wall_ns: int) -> list[CborObservation]:
        if self._mounted is None:
            return []
        return self._mounted.observations(self.data, acquired_at_wall_ns)

    def frame(self) -> WorldState:
        """Capture a complete acquisition for a stepped evaluation."""
        if not self._offline:
            raise RuntimeError("live snapshots belong to SimModule")
        self._sequence += 1
        sim_ns = round(self.data.time * 1e9)
        # A stepped evaluation may supply a deterministic wall clock.
        stamp = None if self.wall_origin_ns is None else self.wall_origin_ns + sim_ns
        self._last_frame = capture(self, self._sequence, self._revision, acquired_at_wall_ns=stamp)
        return self._last_frame

    def snapshot(self) -> WorldState:
        return self._last_frame if self._last_frame is not None else self.frame()

    def advance(
        self,
        steps: int,
        actions: Sequence[JointTargets] = (),
        *,
        on_substep: Callable[[float, mujoco.MjData], None] | None = None,
    ) -> float:
        """Advance a stepped evaluator with the same plant and interface validation as SimModule."""
        if not self._offline or steps < 0:
            raise ValueError("advance requires an offline plant and nonnegative steps")
        for target in actions:
            names = [
                f"{target.entity}/{name}" if f"{target.entity}/{name}" in self._drives else name
                for name in target.names
            ]
            self.apply_action(interfaces(target, [entity_id(name) for name in names]), [])
        for _ in range(steps):
            start = float(self.data.time)
            self._integrate()
            if on_substep is not None:
                on_substep(start, self.data)
        mujoco.mj_forward(self.model, self.data)
        return float(self.data.time)

    def close(self) -> None:
        pass

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._last_frame = None
        if self._mounted is not None:
            self._mounted.reset()
        for name, position in self._initial.items():
            self.data.qpos[self.model.joint(name).qposadr[0]] = position
        mujoco.mj_forward(self.model, self.data)
        self.hold(self.driven_joint_ids)

    def place(self, body: str, pose: tuple[float, ...]) -> None:
        if body not in self.root_ids or len(pose) != 7 or not np.isfinite(pose).all():
            raise ValueError("place requires a free root and finite xyz/xyzw pose")
        b = self.model.body(self.body_ids.index(body) + 1)
        jid = int(b.jntadr[0])
        if b.jntnum[0] != 1 or self.model.jnt_type[jid] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("only floating roots can be placed")
        quat = Rotation.from_quat(pose[3:]).as_quat(scalar_first=True)
        q, v = self.model.jnt_qposadr[jid], self.model.jnt_dofadr[jid]
        self.data.qpos[q : q + 7] = (*pose[:3], *quat)
        self.data.qvel[v : v + 6] = 0
        self.data.qfrc_applied[:] = 0
        self.data.qacc_warmstart[:] = 0
        mujoco.mj_forward(self.model, self.data)
        self._last_frame = None
        if self._mounted is not None:
            self._mounted.invalidate_contacts()
