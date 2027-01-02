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

"""MuJoCo compilation and dynamics. The only dynamics engine in this prototype.

Loads the composed USD through MuJoCo's native importer. Native indices are bound
once. Fixed bodies remain addressable by USD prim paths, including
massless sensor frames.
"""

from collections import Counter
from collections.abc import Callable
import hashlib
import json
from pathlib import Path
import tempfile
from typing import Any

import cbor2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.constants import CACHE_DIR
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.constants import (
    LINEAR_THEN_ANGULAR,
    MOCAP_POSES,
    NS_PER_SECOND,
    WORLD_PATH,
    WXYZ_FROM_XYZW,
    XYZW_FROM_WXYZ,
)
from dimos.sim2.devices import SimulatedRobot, validate
from dimos.sim2.mujoco.mounts import SCALAR_JOINTS, Mounts
from dimos.sim2.mujoco.names import follow
from dimos.sim2.physics.drives import UsdDrive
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
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def usd_without_static_looks(usd: str) -> str:
    """The layer with the looks of what never moves turned off (surfaces that don't collide, outside every rigid body): physics never touches them, and a scene's visual meshes are most of its memory."""
    from dimos.utils.usd_utils.pxr import layer_from, load_pxr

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


# A scene's compiled MjModel depends only on its content, so it is cached under the scene's own revision.
_MODEL_CACHE = CACHE_DIR / "sim2-mjb"


def _scene_cache_key(scene: UsdModel, kinematic: tuple[str, ...] = ()) -> str:
    """A cheap key from the scene's own resolved text (no pxr, no walking referenced assets) and which robots are kinematic: a cache miss just rebuilds, so this only needs to change when either does."""
    digest = hashlib.sha256("\n".join((scene.usd, *kinematic)).encode()).digest()
    bits = np.iinfo(np.uint64).bits
    return f"{int.from_bytes(digest[: bits // 8], 'big'):0{bits // 4}x}"


# What load() reads back instead of the USD (pxr) on a cache hit; an older cache (missing one) is a miss, not a crash.
_CACHED_FIELDS = ("body_frames", "renamed", "frames", "gravity", "drives")


def _load_cached_model(key: str) -> tuple[mujoco.MjModel, dict[str, Any]] | None:
    """The compiled model and everything load() would otherwise read from the USD (pxr) to go with it, or None: a cache miss costs nothing extra."""
    mjb, sidecar = _MODEL_CACHE / f"{key}.mjb", _MODEL_CACHE / f"{key}.json"
    if not (mjb.exists() and sidecar.exists()):
        return None
    try:
        model = mujoco.MjModel.from_binary_path(str(mjb))
        named = json.loads(sidecar.read_text())
        for field_name in _CACHED_FIELDS:
            if field_name not in named:
                raise KeyError(field_name)
        return model, named
    except (ValueError, OSError, KeyError, json.JSONDecodeError) as error:
        logger.warning(
            "Cached compiled model unreadable, rebuilding", path=str(mjb), error=str(error)
        )
        return None


def _save_cached_model(key: str, model: mujoco.MjModel, named: dict[str, Any]) -> None:
    mjb, sidecar = _MODEL_CACHE / f"{key}.mjb", _MODEL_CACHE / f"{key}.json"
    mjb.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=mjb.parent) as staging:
        partial_mjb = Path(staging) / mjb.name
        mujoco.mj_saveModel(model, str(partial_mjb), None)
        partial_mjb.replace(mjb)
        partial_json = Path(staging) / sidecar.name
        partial_json.write_text(json.dumps(named))
        partial_json.replace(sidecar)


class MujocoBackend:
    """The MuJoCo plant SimModule steps; it calls every method on its physics thread."""

    def __init__(self) -> None:
        self._mounted: Mounts | None = None
        self._devices: list[SimulatedRobot] = []

    def configure_mounts(self, devices: list[SimulatedRobot]) -> None:
        validate(devices)
        self._devices = devices

    @property
    def timestep(self) -> float:
        return float(self.model.opt.timestep)

    def load(self, scene: UsdModel, dt_ns: int) -> None:
        mounted = bool(self._devices)
        # Native names compile_world shortened, by the prim path MuJoCo's reader gave them.
        body_frames: dict[str, str] = {}
        renamed: dict[str, str] = {}
        kinematic = tuple(sorted(d.robot_id for d in self._devices if d.kinematic))
        cache_key = _scene_cache_key(scene, kinematic) if mounted else None
        cached = _load_cached_model(cache_key) if cache_key else None
        if cached is not None:
            self.model, named = cached
            body_frames, renamed = named["body_frames"], named["renamed"]
            frames: dict[str, str] = named["frames"]
            gravity_world: tuple[float, ...] = tuple(named["gravity"])
            drives = {path: UsdDrive(*values) for path, values in named["drives"].items()}
        else:
            # Not cached: everything below reads the USD itself (pxr), which a cache hit never needs.
            from dimos.sim2.description import scene_gravity
            from dimos.sim2.physics.drives import usd_drives, usd_with_mjc_servos
            from dimos.utils.usd_utils.frames import world_frame_prims
            from dimos.utils.usd_utils.pxr import open_stage

            gravity_world = scene_gravity(scene)
            if scene.source_path is not None and not scene.source_path.is_absolute():
                # Absolute, so a cached copy of the layer still finds the files beside the scene.
                scene = UsdModel.from_layer(scene.usd, scene.source_path.absolute())
            prims = world_frame_prims(open_stage(scene.usd, root=scene.asset_root))
            frames = {path.lstrip("/"): name for name, path in prims.items()}
            drives = usd_drives(scene.usd, scene.asset_root)
            if mounted:
                from dimos.sim2.mujoco.world import compile_world
                from dimos.sim2.scene import usd_layer

                layer = usd_layer(
                    scene, transform=lambda usd: usd_without_static_looks(usd_with_mjc_servos(usd))
                )
                spec = compile_world(layer, self._devices, body_frames=body_frames, renamed=renamed)
                # The scene's own joints keep the names the plain scene gives them, so contact sampling never renames one.
                scene_joints = {
                    joint.name: frames.get(joint.name.lstrip("/"), joint.name.lstrip("/"))
                    for joint in spec.joints
                    if joint.name.startswith("/")
                }
                for joint in spec.joints:
                    joint.name = scene_joints.get(joint.name, joint.name)
                follow(spec, scene_joints)
                renamed.update(scene_joints)
                self.model = spec.compile()
                assert cache_key is not None
                _save_cached_model(
                    cache_key,
                    self.model,
                    {
                        "body_frames": body_frames,
                        "renamed": renamed,
                        "frames": frames,
                        "gravity": list(gravity_world),
                        "drives": {path: list(drive) for path, drive in drives.items()},
                    },
                )
            else:
                from dimos.sim2.geometry.mujoco import build_scene

                # MuJoCo's USD reader ignores UsdPhysics drives, so spell them as its own servos first.
                servos = UsdModel.from_layer(
                    usd_with_mjc_servos(scene.usd, scene.asset_root), scene.source_path
                )
                self.model = build_scene(servos, dt_ns, gravity_world=gravity_world).compile()
        if mounted:
            self.model.opt.timestep = dt_ns / NS_PER_SECOND
            self.model.opt.gravity[:] = gravity_world
        self.data = mujoco.MjData(self.model)

        self.body_ids = tuple(
            body_frames.get(name, name)
            for name in (self.model.body(i).name or f"body{i}" for i in range(1, self.model.nbody))
        )
        # Free and ball joints have no scalar position, so they are bodies' poses, not joints.
        self.joint_ids = tuple(
            self.model.joint(i).name
            for i in range(self.model.njnt)
            if int(self.model.jnt_type[i]) in SCALAR_JOINTS
        )
        if mounted:
            self._mounted = Mounts(self.model, self._devices, self.joint_ids)
            self._layout = self._mounted.layout
        else:
            # Readers of the world need its layout row even with no robot in it.
            self._layout = Mounts(self.model, [], self.joint_ids).layout
        # The scene's own drives (props, a hand-written arm), then each mounted robot's, by compiled joint name.
        self._initial: dict[str, UsdDrive] = {}
        for path, drive in drives.items():
            native = renamed.get(f"/{path}", frames.get(path, path))
            if native in self.joint_ids:
                self._initial[native] = drive
        if self._mounted is not None:
            self._initial.update(self._mounted.initial)
        # An actuator name need not match its driven joint (in particular, mounted grippers).
        driven = [
            (int(self.model.actuator_trnid[i, 0]), i)
            for i in range(self.model.nu)
            if self.model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
        ]
        counts = Counter(joint for joint, _ in driven)
        self._shared = {
            self.model.joint(joint).name for joint, count in counts.items() if count > 1
        }
        self._drives = {self.model.joint(joint).name: i for joint, i in driven}
        self.driven_joint_ids = tuple(self._drives)
        self.root_ids = tuple(
            self.body_ids[int(self.model.jnt_bodyid[i]) - 1]
            for i in range(self.model.njnt)
            if self.model.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE
        )
        self._selection: tuple[str, ...] | None = None
        self._gain = self.model.actuator_gainprm.copy()
        self._bias = self.model.actuator_biasprm.copy()
        # Each mocap body's (row in body_ids, mocap index); what it carries on at and for how long (s) after its last pose.
        self._mocap = {
            self.body_ids[body - 1]: (body - 1, int(self.model.body_mocapid[body]))
            for body in range(1, self.model.nbody)
            if self.model.body_mocapid[body] >= 0
        }
        self._mocap_velocity = np.zeros((self.model.nmocap, POSITION.stop))
        self._mocap_for = np.zeros(self.model.nmocap)
        self.reset()

    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[NamedCbor]
    ) -> None:
        """Validate before mutation. This backend implements joint targets and posing kinematic bodies (MOCAP_POSES)."""
        poses = [self._mocap_poses(command) for command in cbor_commands]
        if not joint_commands:
            for pose in poses:
                pose()
            return
        # Sim2's motor profile sends all five JointCommand interfaces in one atomic action.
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
        gains = [interfaces.index("kp"), interfaces.index("kd")]
        if not np.isfinite(values).all() or np.any(values[:, gains] < 0):
            raise ValueError("targets must be finite with nonnegative gains")
        ids = []
        for name, row in zip(names, values, strict=True):
            position, _velocity, kp, kd, effort = row
            if name in self._shared:
                raise ValueError(
                    f"{name} is driven by several actuators, so no one target is its own"
                )
            if name not in self._drives:
                raise ValueError(f"not a driven joint: {name}")
            if (kp or kd) and self.model.actuator_biastype[
                self._drives[name]
            ] != mujoco.mjtBias.mjBIAS_AFFINE:
                raise ValueError(f"{name} has no position servo")
            joint = self.model.joint(name)
            if kp and self.model.jnt_limited[joint.id]:
                bounded = np.clip(position, *joint.range)
                # USD keeps limits as 32-bit floats, so allow one 32-bit step of round-off past them.
                if abs(position - bounded) > np.spacing(np.float32(np.abs(joint.range).max())):
                    raise ValueError(f"target outside joint limits: {name}")
                row[interfaces.index("position")] = bounded
            aid = self._drives[name]
            gear = self.model.actuator_gear[aid, 0]
            if (
                self.model.actuator_forcelimited[aid]
                and kp == kd == 0
                and not self.model.actuator_forcerange[aid, 0]
                <= effort / gear
                <= self.model.actuator_forcerange[aid, 1]
            ):
                raise ValueError(f"effort outside limits: {name}")
            ids.append(aid)
        position, velocity, kp, kd, feedforward = values.T
        # An actuator acts on gear * joint coordinate and pushes the joint with gear * its force.
        gear = self.model.actuator_gear[ids, 0]
        self.model.actuator_gainprm[ids] = 0
        # With a kp gain the control stays an actuator position, so ctrlrange still limits position.
        gain = (
            np.where(kp > 0, kp / gear**2, 1.0) if self._mounted is not None else np.ones_like(kp)
        )
        self.model.actuator_gainprm[ids, 0] = gain
        self.model.actuator_biasprm[ids] = 0
        self.model.actuator_biasprm[ids, 1] = -kp / gear**2
        self.model.actuator_biasprm[ids, 2] = -kd / gear**2
        self.data.ctrl[ids] = (kp * position + kd * velocity + feedforward) / (gear * gain)
        if self._mounted is not None:
            self._mounted.commanded(names)
        for pose in poses:
            pose()

    def _mocap_poses(self, command: NamedCbor) -> Callable[[], None]:
        """``command`` validated as a MOCAP_POSES command, as what applies it."""
        if command.entity_id != WORLD_PATH or command.key != MOCAP_POSES:
            raise ValueError(f"unsupported CBOR command: {command.key}")
        try:
            value = cbor2.loads(command.value)
            names = list(value["bodies"])
            poses = np.frombuffer(value["poses"], dtype=np.float64).reshape(len(names), -1)
            velocities = np.frombuffer(value["velocities"], dtype=np.float64).reshape(
                len(names), -1
            )
            carry_s = float(value["for_s"])
        except (KeyError, TypeError, ValueError, cbor2.CBORDecodeError) as error:
            raise ValueError(f"malformed {MOCAP_POSES} command") from error
        if poses.shape[1] != ORIENTATION.stop or velocities.shape[1] != POSITION.stop:
            raise ValueError(f"{MOCAP_POSES} takes a 7-value pose and a 3-value velocity a body")
        unknown = [name for name in names if name not in self._mocap]
        if unknown:
            raise ValueError(f"not kinematic bodies: {unknown[:3]}")
        if not (np.isfinite(poses).all() and np.isfinite(velocities).all() and carry_s >= 0):
            raise ValueError(f"{MOCAP_POSES} values must be finite, for_s nonnegative")
        ids = [self._mocap[name][1] for name in names]

        def apply() -> None:
            self.data.mocap_pos[ids] = poses[:, POSITION]
            self.data.mocap_quat[ids] = poses[:, ORIENTATION][:, WXYZ_FROM_XYZW]
            self._mocap_velocity[ids] = velocities
            self._mocap_for[ids] = carry_s

        return apply

    def _apply_native(self, rows: dict[str, dict[str, float]]) -> None:
        """A direct device command uses the interface of the authored actuator."""
        if len(rows) != 1:
            raise ValueError("native actuators require one interface per command")
        names = list(next(iter(rows.values())))
        targets = {}
        for name in names:
            if name in self._shared:
                raise ValueError(
                    f"{name} is driven by several actuators, so no one target is its own"
                )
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
                self.data.actuator_length[aid] if self._native_kind(aid) == "position" else 0.0
            )

        mujoco.mj_forward(self.model, self.data)

    def step(self) -> None:
        if self._integrate():
            # Refresh derived poses and sensors, which mj_step leaves at the previous step.
            mujoco.mj_forward(self.model, self.data)

    def _integrate(self) -> bool:
        """One solver step, or only the clock while a robot waits for its first command (the whole world waits with it)."""
        if self._mounted is not None and self._mounted.held:
            self.data.time += self.timestep
            return False
        # Kinematic bodies carry on at their commanded velocities until their poses are that old.
        carrying = self._mocap_for > 0
        if carrying.any():
            self.data.mocap_pos[carrying] += self._mocap_velocity[carrying] * self.timestep
            self._mocap_for[carrying] -= self.timestep
        mujoco.mj_step(self.model, self.data)
        return True

    def read_bodies(self) -> Rows:
        """One detached dense buffer, including fixed sensor frames, at this same step."""
        model, data = self.model, self.data
        # World-welded bodies keep zero twist and acceleration rows; links welded to moving ones still move.
        values = np.zeros((len(self.body_ids), BODY_WIDTH))
        values[:, POSITION] = data.xpos[1:]
        values[:, ORIENTATION] = data.xquat[1:, XYZW_FROM_WXYZ]
        if self._mounted is not None and self._mounted.held:
            # The world is frozen (see _integrate); forward dynamics would report free fall.
            return values
        mujoco.mj_rnePostConstraint(model, data)
        # Kinematic bodies move at their commanded velocities, read without a per-body call (a crowd has hundreds).
        posed = model.body_mocapid[1:] >= 0
        if self._mocap:
            rows = [row for row, _ in self._mocap.values()]
            mocap = [index for _, index in self._mocap.values()]
            values[rows, LINEAR_VELOCITY] = np.where(
                self._mocap_for[mocap, None] > 0, self._mocap_velocity[mocap], 0.0
            )
        moving = np.flatnonzero((model.body_weldid[1:] != 0) & ~posed)
        velocity, acceleration = np.empty_like(data.cvel[0]), np.empty_like(data.cacc[0])
        for index in moving.tolist():
            body = index + 1
            row = values[index]
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0)
            mujoco.mj_objectAcceleration(
                model, data, mujoco.mjtObj.mjOBJ_XBODY, body, acceleration, 0
            )
            row[LINEAR_VELOCITY.start : ANGULAR_VELOCITY.stop] = velocity[LINEAR_THEN_ANGULAR]
            row[LINEAR_ACCELERATION.start : ANGULAR_ACCELERATION.stop] = acceleration[
                LINEAR_THEN_ANGULAR
            ]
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

    def read_cbor_observations(self, wall_ns: int) -> list[NamedCbor]:
        return [self._layout if self._mounted is None else self._mounted.layout]

    def close(self) -> None:
        pass

    def interrupt(self) -> None:
        """Nothing to unblock: a MuJoCo step always returns."""

    def reset(self) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self._mocap_velocity[:] = 0.0
        self._mocap_for[:] = 0.0
        if self._mounted is not None:
            self._mounted.reset()
        for name, drive in self._initial.items():
            self.data.qpos[self.model.joint(name).qposadr[0]] = drive.target_position
        mujoco.mj_forward(self.model, self.data)
        self.hold(self.driven_joint_ids)
        # A velocity servo starts at its authored target velocity; hold() would stop it.
        for name, drive in self._initial.items():
            aid = self._drives.get(name)
            if aid is not None and self._native_kind(aid) == "velocity":
                self.data.ctrl[aid] = drive.target_velocity
        # So the first sample's effort is from these velocity targets, not hold()'s.
        mujoco.mj_forward(self.model, self.data)

    def place(self, body: str, pose: tuple[float, ...]) -> None:
        values = np.asarray(pose, dtype=float)
        if (
            body not in self.root_ids
            or values.shape != (ORIENTATION.stop,)
            or not np.isfinite(values).all()
        ):
            raise ValueError("place requires a free root and finite xyz/xyzw pose")
        placed = self.model.body(self.body_ids.index(body) + 1)
        jid = int(placed.jntadr[0])
        if placed.jntnum[0] != 1 or self.model.jnt_type[jid] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("only floating roots can be placed")
        quat = Rotation.from_quat(values[ORIENTATION]).as_quat(scalar_first=True)
        qpos_at, qvel_at = self.model.jnt_qposadr[jid], self.model.jnt_dofadr[jid]
        self.data.qpos[qpos_at : qpos_at + ORIENTATION.stop] = (*values[POSITION], *quat)
        self.data.qvel[qvel_at : qvel_at + len(self.data.cvel[0])] = 0
        self.data.qfrc_applied[:] = 0
        self.data.qacc_warmstart[:] = 0
        mujoco.mj_forward(self.model, self.data)
