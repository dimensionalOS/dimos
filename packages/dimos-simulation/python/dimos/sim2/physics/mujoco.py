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

"""MuJoCo compilation and dynamics. The only dynamics engine in this prototype.

Loads the composed USD through MuJoCo's native importer. Native indices are bound
once. Fixed bodies remain addressable by USD prim paths, including
massless sensor frames.
"""

from collections.abc import Callable, Iterable, Mapping, Sequence
import uuid

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.CborCommand import CborCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.devices import SimulatedRobot, validate
from dimos.sim2.geometry.mujoco import compile_scene
from dimos.sim2.mujoco.mounts import Mounts
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.physics.drives import usd_drives, usd_with_mjc_servos
from dimos.sim2.physics.interface import capture
from dimos.sim2.projection import JointTargets, interfaces
from dimos.sim2.scene import usd_layer
from dimos.sim2.state import (
    ANGULAR_ACCELERATION,
    ANGULAR_VELOCITY,
    BODY_WIDTH,
    LINEAR_ACCELERATION,
    LINEAR_VELOCITY,
    ORIENTATION,
    POSITION,
    Rows,
)
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr, open_stage


def usd_without_static_looks(usd: str) -> str:
    """The layer with the looks of what never moves turned off (surfaces that don't collide, outside every rigid body): physics never touches them, and a scene's visual meshes are most of its memory."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a scene", None)
    stage = pxr.Usd.Stage.Open(layer)
    physics = pxr.UsdPhysics
    looks = []
    prims = iter(pxr.Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in prims:
        if prim.HasAPI(physics.RigidBodyAPI) or prim.HasAPI(physics.ArticulationRootAPI):
            prims.PruneChildren()
        elif prim.IsA(pxr.UsdGeom.Gprim):
            enabled = prim.GetAttribute("physics:collisionEnabled")
            if not prim.HasAPI(physics.CollisionAPI) or (enabled and enabled.Get() is False):
                looks.append(prim)
    for prim in looks:
        prim.SetActive(False)
    return str(layer.ExportToString()) if looks else usd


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
    ) -> None:
        self._mounted: Mounts | None = None
        self._devices: list[SimulatedRobot] = []
        self._object_rates: Mapping[str, float] = {}
        self._offline = scene is not None
        self.wall_origin_ns: int | None = None
        self._last_frame: WorldState | None = None
        if scene is not None:
            self._revision = scene_revision(scene)
            self._clock = uuid.uuid4().hex
            self._sequence = 0
            self.configure_mounts(list(simulated), object_contact_rates or {})
            self.load(scene, 2_000_000)

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None:
        validate(devices)
        self._devices = devices
        self._object_rates = object_contact_rates

    @property
    def timestep(self) -> float:
        return float(self.model.opt.timestep)

    def load(
        self, scene: UsdModel, dt_ns: int, gravity_world: tuple[float, float, float] = (0, 0, -9.81)
    ) -> None:
        self.usd = scene.usd
        body_frames: dict[str, str] = {}
        mounted = bool(self._devices or self._object_rates or self._offline)
        if mounted:
            layer = usd_layer(
                scene, transform=lambda usd: usd_without_static_looks(usd_with_mjc_servos(usd))
            )
            self.model = compile_world(layer, self._devices, body_frames=body_frames).compile()
            if not self._offline:
                self.model.opt.timestep = dt_ns / 1e9
            self.model.opt.gravity[:] = gravity_world
        else:
            self.model = compile_scene(scene, dt_ns, gravity_world=gravity_world)
        self.data = mujoco.MjData(self.model)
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
        if mounted:
            self._mounted = Mounts(
                self.model, self._devices, self._object_rates, self.joint_ids, self.body_ids
            )
            self._initial = self._mounted.initial
        else:
            # MuJoCo names a joint by its tf frame (_bind_names), which differs from its prim path once it is mounted on a spawn point.
            frames = {
                path: name
                for name, path in world_frame_prims(
                    open_stage(scene.usd, root=scene.asset_root)
                ).items()
            }
            self._initial = {
                frames.get(n, n): values[2] for n, values in usd_drives(scene.usd, root).items()
            }
        # An actuator name need not match its driven joint (in particular, mounted grippers).
        self._drives = {
            self.model.joint(int(self.model.actuator_trnid[i, 0])).name: i
            for i in range(self.model.nu)
            if self.model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
        }
        self.driven_joint_ids = tuple(self._drives)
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
        # ROS JointCommand carries one interface across named joints. Sim2's
        # motor profile supplies all five interfaces in one atomic action.
        interfaces = ("position", "velocity", "kp", "kd", "effort")
        rows: dict[str, dict[str, float]] = {}
        for command in joint_commands:
            names = list(command.joint_names)
            if (
                command.joint_names_length != len(names)
                or command.values_length != len(command.values)
                or len(names) != len(command.values)
                or not names
                or not all(names)
                or len(set(names)) != len(names)
            ):
                raise ValueError(
                    "interface requires matching values and unique, nonempty joint IDs"
                )
            if command.interface_name not in interfaces or command.interface_name in rows:
                raise ValueError("unknown or duplicate motor interface")
            rows[command.interface_name] = dict(zip(names, command.values, strict=True))
        if self._mounted is not None:
            if "kp" not in rows and "kd" not in rows:
                self._apply_native(rows)
                return
            if "kp" in rows and "position" not in rows and not any(rows["kp"].values()):
                rows["position"] = dict.fromkeys(rows["kp"], 0.0)
            if {"kp", "kd", "position"} <= set(rows):
                for key in ("effort", "velocity"):
                    rows.setdefault(key, dict.fromkeys(rows["position"], 0.0))
        if set(rows) != set(interfaces):
            raise ValueError("motor action requires position, velocity, kp, kd and effort")
        names = list(rows["position"])
        if any(set(row) != set(names) for row in rows.values()):
            raise ValueError("motor interfaces must address the same joint set")
        values = np.asarray([[rows[interface][name] for interface in interfaces] for name in names])
        if not np.isfinite(values).all() or np.any(values[:, 2:4] < 0):
            raise ValueError("targets must be finite with nonnegative gains")
        ids = []
        for name, row in zip(names, values, strict=True):
            position, _velocity, kp, kd, effort = row
            if name not in self._drives:
                raise ValueError(f"not a driven joint: {name}")
            if (kp or kd) and self.model.actuator_biastype[
                self._drives[name]
            ] != mujoco.mjtBias.mjBIAS_AFFINE:
                raise ValueError(f"{name} has no position servo")
            joint = self.model.joint(name)
            if kp and self.model.jnt_limited[joint.id]:
                bounded = np.clip(position, *joint.range)
                # USD degrees -> URDF radians -> decimal text can round a
                # boundary slightly beyond the native importer's limit.
                if abs(position - bounded) > 1e-10:
                    raise ValueError(f"target outside joint limits: {name}")
                row[0] = bounded
            aid = self._drives[name]
            if (
                self.model.actuator_forcelimited[aid]
                and kp == kd == 0
                and not self.model.actuator_forcerange[aid, 0]
                <= effort
                <= self.model.actuator_forcerange[aid, 1]
            ):
                raise ValueError(f"effort outside limits: {name}")
            ids.append(aid)
        position, velocity, kp, kd, feedforward = values.T
        self.model.actuator_gainprm[ids] = 0
        # USD-native servos may constrain *position* controls. Keep the
        # corresponding gain so ctrlrange remains a position limit.
        gain = np.where(kp > 0, kp, 1.0) if self._mounted is not None else np.ones_like(kp)
        self.model.actuator_gainprm[ids, 0] = gain
        self.model.actuator_biasprm[ids] = 0
        self.model.actuator_biasprm[ids, 1] = -kp
        self.model.actuator_biasprm[ids, 2] = -kd
        self.data.ctrl[ids] = (kp * position + kd * velocity + feedforward) / gain
        if self._mounted is not None:
            self._mounted.commanded(names)

    def _apply_native(self, rows: dict[str, dict[str, float]]) -> None:
        """A direct device command uses the interface of the authored actuator."""
        if len(rows) != 1:
            raise ValueError("native actuators require one interface per command")
        names = list(next(iter(rows.values())))
        targets = {}
        for name in names:
            if name not in self._drives:
                raise ValueError(f"not a driven joint: {name}")
            aid = self._drives[name]
            kind = self._native_kind(aid)
            if kind not in rows or not np.isfinite(rows[kind][name]):
                raise ValueError(f"{name} requires a finite {kind} target")
            value = rows[kind][name]
            if self.model.actuator_ctrllimited[aid]:
                low, high = self.model.actuator_ctrlrange[aid]
                if not low <= value <= high:
                    raise ValueError(f"target outside actuator limits: {name}")
            targets[aid] = value
        for aid, value in targets.items():
            self.model.actuator_gainprm[aid] = self._gain[aid]
            self.model.actuator_biasprm[aid] = self._bias[aid]
            self.data.ctrl[aid] = value
        assert self._mounted is not None
        self._mounted.commanded(names)

    def _native_kind(self, aid: int) -> str:
        if self.model.actuator_biastype[aid] == mujoco.mjtBias.mjBIAS_NONE:
            return "effort"
        return "position" if self._bias[aid, 1] != 0 else "velocity"

    def hold(self, joints: tuple[str, ...]) -> None:
        for name in joints:
            aid = self._drives[name]
            self.model.actuator_gainprm[aid] = self._gain[aid]
            self.model.actuator_biasprm[aid] = self._bias[aid]
            self.data.ctrl[aid] = (
                self.data.qpos[self.model.joint(name).qposadr[0]]
                if self._native_kind(aid) == "position"
                else 0.0
            )

        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        if self._mounted is not None and self._mounted.held:
            # Policy-driven free bases need fresh initial IMU + encoders before the first write.
            self.data.time += self.timestep
            return
        mujoco.mj_step(self.model, self.data)
        # mj_step leaves derived positions/sensors at the previous integration boundary.
        # Refresh for coherent pose, joint and accelerometer samples at the new time.
        mujoco.mj_forward(self.model, self.data)

    def read_bodies(self) -> Rows:
        """One detached dense buffer, including fixed sensor frames, at this same step."""
        model, data = self.model, self.data
        # World-welded bodies have zero physical twist and acceleration, even
        # under gravity. Keep their poses and rows, skip two native calls per
        # fixed body. An offset sensor welded to a moving link still moves.
        values = np.zeros((len(self.body_ids), BODY_WIDTH))
        values[:, POSITION] = data.xpos[1:]
        values[:, ORIENTATION] = data.xquat[1:, (1, 2, 3, 0)]
        if self._mounted is not None and self._mounted.held:
            # step() freezes the whole model until the first accepted commands.
            # Forward dynamics would instead report unsupported bodies in free fall.
            return values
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
        return values

    def read_joints(self, joint_ids: tuple[str, ...]) -> JointState:
        if joint_ids != self._selection:
            if not set(joint_ids) <= set(self.joint_ids):
                raise ValueError("only scalar joint coordinates are supported")
            ids = np.asarray([self.model.joint(n).id for n in joint_ids], dtype=int)
            self._q, self._v = self.model.jnt_qposadr[ids], self.model.jnt_dofadr[ids]
            self._selection = joint_ids
        q, v = self._q, self._v
        count = len(joint_ids)
        return JointState(
            name_length=count,
            position_length=count,
            velocity_length=count,
            effort_length=count,
            name=list(joint_ids),
            position=self.data.qpos[q].tolist(),
            velocity=self.data.qvel[v].tolist(),
            effort=self.data.qfrc_actuator[v].tolist(),
        )

    def read_cbor_observations(self, acquired_at_wall_ns: int) -> list[CborObservation]:
        if self._mounted is None:
            return []
        return self._mounted.observations(self.data, acquired_at_wall_ns)

    def frame(self) -> WorldState:
        """Capture a complete acquisition for a stepped evaluation."""
        if not self._offline:
            raise RuntimeError("live snapshots belong to SimModule")
        self._sequence += 1
        header = SampleHeader(
            clock_id=self._clock,
            time_ns=round(self.data.time * 1e9),
            source_id="eval",
            sequence=self._sequence,
            frame_id="world",
        )
        # A stepped evaluation may supply a deterministic wall clock.
        stamp = None if self.wall_origin_ns is None else self.wall_origin_ns + header.time_ns
        self._last_frame = capture(self, header, self._revision, acquired_at_wall_ns=stamp)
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
            self.apply_action(interfaces(target, names), [])
        for _ in range(steps):
            start = float(self.data.time)
            mujoco.mj_step(self.model, self.data)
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
