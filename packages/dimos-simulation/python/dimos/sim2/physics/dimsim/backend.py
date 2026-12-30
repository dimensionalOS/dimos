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

"""DimSim's Rapier physics, driven one fixed step at a time by SimModule.

The engine handles free props and planar bases with x/y/yaw velocity drives.
Use MuJoCo for articulated dynamics. Scheduling, observations and acquisition
clocks are owned by the same module for both backends.
"""

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess
from typing import Any

import numpy as np
from pydantic import BaseModel, Field
from scipy.spatial.transform import Rotation

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.description import scene_gravity
from dimos.sim2.devices import SimulatedRobot, validate
from dimos.sim2.mujoco.names import short_names
from dimos.sim2.physics.dimsim.scene import PURPOSES, stage_bodies
from dimos.sim2.physics.interface import JointLayout, LayoutEntity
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
from dimos.utils.deno import ensure_deno
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import frame_name, load_pxr, open_stage

WORLD = Path(__file__).with_name("world.ts")


@dataclass(frozen=True)
class PlanarServos:
    names: tuple[str, str, str]
    mount_yaw: float
    start: tuple[float, float, float]
    start_yaw: float
    tip: str
    x_link: str
    y_link: str


class DimSimControllerConfig(BaseModel):
    """The character controller that moves DimSim's robots, as DimSim's ServerPhysics sets it."""

    # The gap kept from obstacles; larger snags less, smaller hugs walls closer.
    offset_m: float = Field(default=0.05, ge=0)
    # The tallest step a robot climbs, and the narrowest tread it needs to land on.
    max_step_height_m: float = Field(default=0.25, ge=0)
    min_step_width_m: float = Field(default=0.15, ge=0)
    # How far down a robot snaps back to the ground after a step or a slope.
    ground_snap_m: float = Field(default=0.5, ge=0)
    # The steepest slope a robot climbs.
    max_slope_deg: float = Field(default=45, ge=0, le=90)
    # The largest piece of a turn checked for collisions at once; smaller catches thinner obstacles.
    turn_check_deg: float = Field(default=2, gt=0)


class DimSimBackend:
    """Select planar robots by their USD mount namespaces. Other rigid objects are props."""

    def __init__(
        self, robots: tuple[str, ...] = (), controller: DimSimControllerConfig | None = None
    ) -> None:
        self._robots = robots
        self._controller = controller or DimSimControllerConfig()
        self._devices: dict[str, SimulatedRobot] = {}
        self._layout: JointLayout | None = None
        # The joints the last read published, which the layout row indexes into; all of them until a read.
        self._selection: tuple[str, ...] | None = None
        self._world: subprocess.Popen[str] | None = None

    def configure_mounts(
        self, devices: list[SimulatedRobot], object_contact_rates: Mapping[str, float]
    ) -> None:
        """Discover the same mounted velocity servos as MuJoCo, without emulating articulation."""
        validate(devices)
        if object_contact_rates or any(device.contact_rate_hz for device in devices):
            raise ValueError("DimSim does not export solved contact forces")
        if any(device.free or device.held_until_commanded for device in devices):
            raise ValueError("DimSim requires a mounted planar base, use MuJoCo for free robots")
        mounts = {device.robot_id: device for device in devices}
        if self._robots and set(self._robots) != set(mounts):
            raise ValueError("configured and discovered DimSim robot names differ")
        self._devices = mounts
        self._robots = tuple(mounts)

    def load(self, scene: UsdModel, dt_ns: int) -> None:
        if self._world is not None:
            raise RuntimeError("DimSim already loaded")
        self._pxr = pxr = load_pxr()
        self._stage = open_stage(scene.usd, root=scene.asset_root)
        if (
            pxr.UsdGeom.StageHasAuthoredMetersPerUnit(self._stage)
            and pxr.UsdGeom.GetStageMetersPerUnit(self._stage) != 1
        ):
            raise ValueError("DimSim reads USD in meters; author metersPerUnit = 1")
        self._frames = {path: name for name, path in world_frame_prims(self._stage).items()}
        self._initial = {
            self._name(prim): _pose(pxr, prim)
            for prim in self._stage.Traverse()
            if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
        }
        self.body_ids = tuple(self._initial)
        # A mount role need not be the underlying prim path.
        mounts = {name: path for path, name in self._frames.items()}
        paths = {name: mounts.get(name, name) for name in self._robots}
        bodies, meshes = stage_bodies(pxr, self._stage, exclude=paths.values())
        robots = {name: self._robot(name, path) for name, path in paths.items()}
        self._servos = {name: s for name, (s, _) in robots.items()}
        self._mounts = self._mounted_frames()
        self.joint_ids = tuple(n for servo in self._servos.values() for n in servo.names)
        self.driven_joint_ids = self.joint_ids
        self.root_ids = tuple(b["name"] for b in bodies if "mass" in b)
        layout: list[LayoutEntity] = [
            (
                name,
                self.body_ids.index(servo.tip),
                list(servo.names),
                True,
                self._devices[name].odom_frame if name in self._devices else None,
            )
            for name, servo in self._servos.items()
        ]
        short = short_names(self.root_ids)
        layout.extend(
            (short[name], self.body_ids.index(name), [], False, None)
            for name in self.root_ids
            if short[name] not in self._servos
        )
        self._layout = JointLayout(layout)
        self._init = dict(
            op="init",
            timestep=dt_ns / 1e9,
            gravity=scene_gravity(scene),
            controller=self._controller.model_dump(),
            bodies=bodies,
            meshes=meshes,
            robots=[box for _, box in robots.values()],
        )
        self._world = subprocess.Popen(
            [
                ensure_deno(),
                "run",
                "--quiet",
                "--no-config",
                "--frozen",
                f"--lock={WORLD.with_name('deno.lock')}",
                str(WORLD),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            self.reset()
        except BaseException:
            self.close()
            raise

    def _mounted_frames(self) -> list[tuple[str, str, Rows, Rotation]]:
        """Rigid attachments follow a servo link even without their own Rapier shape."""
        parents = {}
        for prim in self._stage.Traverse():
            if not prim.IsA(self._pxr.UsdPhysics.FixedJoint):
                continue
            joint = self._pxr.UsdPhysics.FixedJoint(prim)
            parent, child = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
            if parent and child and joint.GetJointEnabledAttr().Get():
                parents[self._name(self._stage.GetPrimAtPath(child[0]))] = self._name(
                    self._stage.GetPrimAtPath(parent[0])
                )
        moving = {
            link
            for servo in self._servos.values()
            for link in (servo.x_link, servo.y_link, servo.tip)
        }
        mounts = []
        for frame in parents.keys() & self._initial.keys():
            link = frame
            seen = set()
            while link in parents and link not in seen and link not in moving:
                seen.add(link)
                link = parents[link]
            if link not in moving or frame == link:
                continue
            # Flatten a chain of fixed mounts into a single link-to-frame offset.
            base, tip = self._initial[link], self._initial[frame]
            inverse = Rotation.from_quat(base[ORIENTATION]).inv()
            mounts.append(
                (
                    link,
                    frame,
                    inverse.apply(np.subtract(tip[POSITION], base[POSITION])),
                    inverse * Rotation.from_quat(tip[ORIENTATION]),
                )
            )
        return mounts

    def interrupt(self) -> None:
        """Unblock a call waiting on the worker, from any thread: the call then raises."""
        process = self._world
        if process is not None:
            process.kill()

    def _name(self, prim: Any) -> str:
        path = str(prim.GetPath()).lstrip("/")
        return self._frames.get(path, path)

    def close(self) -> None:
        process, self._world = self._world, None
        if process is not None:
            # The worker holds no state worth a clean exit.
            process.kill()
            process.wait()
            if process.stdin is not None:
                process.stdin.close()
            if process.stdout is not None:
                process.stdout.close()

    def _call(self, request: dict[str, Any]) -> dict[str, Any]:
        process = self._world
        if process is None or process.stdin is None or process.stdout is None:
            raise RuntimeError("DimSim is closed")
        try:
            process.stdin.write(json.dumps(request, allow_nan=False) + "\n")
            process.stdin.flush()
            line = process.stdout.readline()
        except OSError as error:
            raise RuntimeError(f"DimSim exited ({process.poll()})") from error
        if not line:
            raise RuntimeError(f"DimSim exited ({process.poll()})")
        reply: dict[str, Any] = json.loads(line)
        if "error" in reply:
            raise ValueError(reply["error"])
        return reply

    def reset(self) -> None:
        self._commands = dict.fromkeys(self.joint_ids, 0.0)
        self._bodies = {
            name: np.array((*pose, *([0.0] * (BODY_WIDTH - ORIENTATION.stop))))
            for name, pose in self._initial.items()
        }
        self._joints: dict[str, tuple[float, float]] = {}
        self._update(self._call(self._init))

    def place(self, body_id: str, pose: tuple[float, ...]) -> None:
        if (
            body_id not in self.root_ids
            or len(pose) != ORIENTATION.stop
            or not np.isfinite(pose).all()
        ):
            raise ValueError("place requires a free root and finite xyz/xyzw pose")
        quaternion = Rotation.from_quat(pose[ORIENTATION]).as_quat()
        self._update(
            self._call(dict(op="place", name=body_id, pose=[*pose[POSITION], *quaternion]))
        )

    def step(self) -> None:
        self._update(self._call({"op": "step"}))

    def _update(self, reply: dict[str, Any]) -> None:
        # Rapier reports sleeping bodies once, when they enter sleep, with zero motion.
        for name, body in reply["entities"].items():
            values = np.asarray(
                [*body["pos"], *body["quat"], *body["velocity"], *body["acceleration"]], dtype=float
            )
            if name in self._servos:
                self._observe_base(self._servos[name], values, body["yaw"])
            elif name in self._bodies:
                self._bodies[name] = values

        for link, frame, offset, orientation in self._mounts:
            base, mounted = self._bodies[link], self._bodies[frame]
            rotation = Rotation.from_quat(base[ORIENTATION])
            arm = rotation.apply(offset)
            tangential = np.cross(base[ANGULAR_VELOCITY], arm)
            mounted[:] = base
            mounted[POSITION] += arm
            mounted[ORIENTATION] = (rotation * orientation).as_quat()
            mounted[LINEAR_VELOCITY] += tangential
            mounted[LINEAR_ACCELERATION] += np.cross(base[ANGULAR_ACCELERATION], arm) + np.cross(
                base[ANGULAR_VELOCITY], tangential
            )

    def _observe_base(self, servo: PlanarServos, values: Rows, yaw: float) -> None:
        cosine, sine = math.cos(servo.mount_yaw), math.sin(servo.mount_yaw)
        axes = np.asarray([[cosine, sine], [-sine, cosine]])
        xy = axes @ (values[POSITION][:2] - servo.start[:2])
        velocity = axes @ values[LINEAR_VELOCITY][:2]
        acceleration = axes @ values[LINEAR_ACCELERATION][:2]
        self._joints[servo.names[0]] = (float(xy[0]), float(velocity[0]))
        self._joints[servo.names[1]] = (float(xy[1]), float(velocity[1]))
        self._joints[servo.names[2]] = (yaw - servo.start_yaw, float(values[ANGULAR_VELOCITY][2]))
        for moved_axes, link in enumerate((servo.x_link, servo.y_link), 1):
            row = self._bodies[link]
            row[POSITION][:2] = self._initial[link][:2] + xy[:moved_axes] @ axes[:moved_axes]
            row[LINEAR_VELOCITY][:2] = velocity[:moved_axes] @ axes[:moved_axes]
            row[LINEAR_ACCELERATION][:2] = acceleration[:moved_axes] @ axes[:moved_axes]
        self._bodies[servo.tip] = values

    def read_bodies(self) -> Rows:
        return np.array([self._bodies[name] for name in self.body_ids], dtype=float).reshape(
            -1, BODY_WIDTH
        )

    def read_joints(self, joint_ids: tuple[str, ...]) -> JointState:
        if not set(joint_ids) <= self._joints.keys():
            raise ValueError("unknown planar joint")
        self._selection = joint_ids
        count = len(joint_ids)
        return JointState(
            name_length=count,
            position_length=count,
            velocity_length=count,
            effort_length=count,
            name=list(joint_ids),
            position=[self._joints[n][0] for n in joint_ids],
            velocity=[self._joints[n][1] for n in joint_ids],
            effort=[0.0] * count,
        )

    def read_cbor_observations(self, wall_ns: int) -> list[NamedCbor]:
        if self._layout is None:
            return []
        return [
            self._layout.row(self._selection if self._selection is not None else self.joint_ids)
        ]

    def hold(self, joint_ids: tuple[str, ...]) -> None:
        self._drive(dict.fromkeys(joint_ids, 0.0))

    def apply_action(
        self, joint_commands: list[JointCommand], cbor_commands: list[NamedCbor]
    ) -> None:
        if cbor_commands:
            raise ValueError("DimSim does not implement CBOR operations")
        wanted: dict[str, float] = {}
        for cmd in joint_commands:
            if (
                cmd.interface_name != "velocity"
                or not cmd.joint_names
                or len(cmd.joint_names) != cmd.joint_names_length
                or len(cmd.values) != cmd.values_length
                or len(cmd.joint_names) != len(cmd.values)
            ):
                raise ValueError("DimSim expects named planar velocity commands")
            for name, value in zip(cmd.joint_names, cmd.values, strict=True):
                if name in wanted or not math.isfinite(value):
                    raise ValueError("duplicate or nonfinite planar velocity")
                wanted[name] = value
        self._drive(wanted)

    def _drive(self, wanted: dict[str, float]) -> None:
        if not wanted.keys() <= self._commands.keys():
            raise ValueError("unknown planar drive")
        proposed = self._commands | wanted
        commands = []
        for robot, servo in self._servos.items():
            if wanted.keys().isdisjoint(servo.names):
                continue
            vx, vy, wz = (proposed[n] for n in servo.names)
            cosine, sine = math.cos(servo.mount_yaw), math.sin(servo.mount_yaw)
            commands.append(
                dict(
                    entity=robot,
                    linear=[vx * cosine - vy * sine, vx * sine + vy * cosine, 0.0],
                    angular=[0.0, 0.0, wz],
                )
            )
        self._call(dict(op="velocity", commands=commands))
        self._commands = proposed

    def _robot(self, robot_id: str, path: str) -> tuple[PlanarServos, dict[str, Any]]:
        """The robot's servos, and the box the world moves for it: its colliders' bound, placed and turned (about z) as its moving body is."""
        pxr, stage = self._pxr, self._stage
        owned = f"/{path}/"
        prims = [p for p in stage.Traverse() if owned in f"{p.GetPath().pathString}/"]
        bodies = {p.GetPath().pathString: p for p in prims if p.HasAPI(pxr.UsdPhysics.RigidBodyAPI)}
        if not bodies:
            raise KeyError(
                f"{robot_id}: no rigid body of it in the world; a robot is grafted into the "
                f"world by mounting it, so mount it onto a frame of the scene"
            )
        x_slider, y_slider, yaw_joint, moving, mount_yaw = _planar_joints(pxr, robot_id, prims)
        at = pxr.Usd.TimeCode.Default()
        placed = pxr.UsdGeom.Xformable(moving).ComputeLocalToWorldTransform(at)
        inverse = placed.GetInverse()
        cache = pxr.UsdGeom.BBoxCache(at, PURPOSES)
        colliders = [p for p in prims if p.HasAPI(pxr.UsdPhysics.CollisionAPI)]
        guide = pxr.UsdGeom.Tokens.guide
        shaped = colliders or [
            p for p in prims if pxr.UsdGeom.Imageable(p).ComputePurpose() != guide
        ]
        corners = []
        for prim in shaped:
            if not prim.IsA(pxr.UsdGeom.Gprim):
                continue
            aligned = cache.ComputeWorldBound(prim).Transform(inverse).ComputeAlignedRange()
            if not aligned.IsEmpty():
                corners += [np.array(aligned.GetMin()), np.array(aligned.GetMax())]
        if not corners:
            raise ValueError(f"{robot_id}: it has no geometry to be the size of")
        low, high = np.min(corners, axis=0), np.max(corners, axis=0)
        x_start, y_start, z_start = (float(v) for v in placed.ExtractTranslation())
        start = (x_start, y_start, z_start)
        start_yaw = _yaw(pxr, placed)

        names = tuple(
            f"{robot_id}/{frame_name(joint)}" if robot_id in self._devices else self._name(joint)
            for joint in (x_slider, y_slider, yaw_joint)
        )
        servos = PlanarServos(
            names=(names[0], names[1], names[2]),
            mount_yaw=mount_yaw,
            start=start,
            start_yaw=start_yaw,
            tip=self._name(moving),
            x_link=self._name(
                stage.GetPrimAtPath(pxr.UsdPhysics.Joint(x_slider).GetBody1Rel().GetTargets()[0])
            ),
            y_link=self._name(
                stage.GetPrimAtPath(pxr.UsdPhysics.Joint(y_slider).GetBody1Rel().GetTargets()[0])
            ),
        )
        box = {
            "id": robot_id,
            "pos": list(start),
            "yaw": start_yaw,
            "halfExtents": ((high - low) / 2).tolist(),
            "center": ((high + low) / 2).tolist(),
            "mass": _robot_mass(pxr, prims),
            # With an anchored root, only x, y and yaw are published, so the world keeps its height.
            "planar": True,
        }
        return servos, box


def _planar_joints(
    pxr: Any, robot_id: str, prims: Sequence[Any]
) -> tuple[Any, Any, Any, Any, float]:
    """A robot's slide along x, its slide along y, its turn about z, the body the turn moves, and the yaw x slides along."""
    found: dict[str, list[Any]] = {"x": [], "y": [], "yaw": []}
    directions: dict[Any, Any] = {}
    for prim in prims:
        if not prim.IsA(pxr.UsdPhysics.Joint) or prim.IsA(pxr.UsdPhysics.FixedJoint):
            continue
        if pxr.UsdPhysics.Joint(prim).GetJointEnabledAttr().Get() is False:
            continue
        typed = (
            pxr.UsdPhysics.PrismaticJoint(prim)
            if prim.IsA(pxr.UsdPhysics.PrismaticJoint)
            else pxr.UsdPhysics.RevoluteJoint(prim)
            if prim.IsA(pxr.UsdPhysics.RevoluteJoint)
            else None
        )
        if typed is None:
            raise ValueError(f"{robot_id}: DimSim moves only x/y/yaw servos, not {prim.GetPath()}")
        low, high = typed.GetLowerLimitAttr().Get(), typed.GetUpperLimitAttr().Get()
        if any(limit is not None and math.isfinite(limit) for limit in (low, high)):
            raise ValueError(
                f"{robot_id}: DimSim's planar servos have no travel limits, {prim.GetPath()} does"
            )
        # The authored axis turns with the joint frame (localRot0), then with body0.
        axis = pxr.Gf.Vec3d(*(float(token == str(typed.GetAxisAttr().Get())) for token in "XYZ"))
        direction = _joint_frame(pxr, prim).TransformDir(axis).GetNormalized()
        directions[prim] = direction
        body0 = _joint_frame(pxr, prim, local=False)
        local = body0.GetInverse().TransformDir(direction)
        kind = (
            ("x" if np.isclose(abs(local[0]), 1) else "y" if np.isclose(abs(local[1]), 1) else None)
            if prim.IsA(pxr.UsdPhysics.PrismaticJoint)
            else ("yaw" if np.isclose(local[2], 1) else None)
        )
        if kind is None:
            raise ValueError(f"{robot_id}: {prim.GetPath()} is no x/y slide or turn about +z")
        found[kind].append(prim)
    wrong = [kind for kind, joints in found.items() if len(joints) != 1]
    if wrong:
        raise ValueError(
            f"{robot_id}: the dimsim world moves a robot on exactly three servos, a prismatic joint "
            f"along X, one along Y and a revolute about Z, and it has {wrong} missing or repeated"
        )
    (x_slider,), (y_slider,), (yaw_joint,) = found["x"], found["y"], found["yaw"]
    x_direction, y_direction = directions[x_slider], directions[y_slider]
    if not np.isclose(pxr.Gf.Cross(x_direction, y_direction)[2], 1):
        raise ValueError(f"{robot_id}: its y slide must run 90 degrees left of its x slide")
    targets = pxr.UsdPhysics.Joint(yaw_joint).GetBody1Rel().GetTargets()
    moving = yaw_joint.GetStage().GetPrimAtPath(targets[0]) if targets else None
    if moving is None or not moving.IsValid():
        raise ValueError(f"{robot_id}: its yaw joint {yaw_joint.GetPath()} turns no body")
    return x_slider, y_slider, yaw_joint, moving, math.atan2(x_direction[1], x_direction[0])


def _joint_frame(pxr: Any, joint: Any, local: bool = True) -> Any:
    """Where a joint's body0 holds it, in the world (body0's own frame when not ``local``)."""
    joined = pxr.UsdPhysics.Joint(joint)
    targets = joined.GetBody0Rel().GetTargets()
    at = pxr.Usd.TimeCode.Default()
    body = joint.GetStage().GetPrimAtPath(targets[0]) if targets else None
    world = (
        pxr.UsdGeom.Xformable(body).ComputeLocalToWorldTransform(at)
        if body is not None and body.IsValid()
        else pxr.Gf.Matrix4d(1.0)
    )
    if not local:
        return world
    position = joined.GetLocalPos0Attr().Get() or pxr.Gf.Vec3f(0, 0, 0)
    rotation = joined.GetLocalRot0Attr().Get() or pxr.Gf.Quatf(1, 0, 0, 0)
    local = pxr.Gf.Matrix4d().SetRotate(
        pxr.Gf.Rotation(pxr.Gf.Quatd(rotation))
    ) * pxr.Gf.Matrix4d().SetTranslate(pxr.Gf.Vec3d(position))
    return local * world


def _yaw(pxr: Any, placed: Any) -> float:
    forward = placed.TransformDir(pxr.Gf.Vec3d(1, 0, 0))
    return math.atan2(forward[1], forward[0])


def _pose(pxr: Any, prim: Any) -> tuple[float, ...]:
    placed = pxr.Gf.Transform(
        pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default())
    )
    quat = placed.GetRotation().GetQuat()
    imaginary = quat.GetImaginary()
    return (
        *(float(v) for v in placed.GetTranslation()),
        *(float(v) for v in imaginary),
        float(quat.GetReal()),
    )


def _robot_mass(pxr: Any, prims: Iterable[Any]) -> float:
    total = 0.0
    for prim in prims:
        attribute = pxr.UsdPhysics.MassAPI(prim).GetMassAttr()
        if attribute and attribute.HasAuthoredValue():
            total += float(attribute.Get() or 0.0)
    if total <= 0:
        raise ValueError(
            "a dimsim robot pushes what it walks into as hard as its mass, and this one has none in its USD"
        )
    return total
