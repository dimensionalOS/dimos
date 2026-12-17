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

"""The DimSim backend's engine: DimSim's Rapier world (world/world.ts beside this file), run by Deno and stepped over stdin."""

from collections.abc import Iterable, Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess
from threading import Lock, Thread
import time
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.protocols.names import resolve
from dimos.packages.sim2.protocols.sim import (
    GRAVITY,
    ODOM_FRAME,
    REFUSED,
    ROBOT,
    Action,
    CborKeyValueCommand,
    JointCommand,
    SimulatedRobot,
    WorldWriter,
)
from dimos.packages.sim2.protocols.world_msgs.WorldObservations import WorldObservations
from dimos.packages.sim2_dimsim.modules.dimsim.scene import (
    PURPOSES,
    is_guide,
    rigid_body,
    stage_bodies,
)
from dimos.utils.deno import ensure_deno
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel

logger = setup_logger()

# The Deno world dimsim steps, shipped with this package.
WORLD_DIR = Path(__file__).parent / "world"
STILL = (0.0,) * 6


@dataclass(frozen=True)
class PlanarServos:
    """A robot's three servos as dimsim moves it: a slide along its mount's x, one along its y, and a turn about z."""

    names: tuple[str, str, str]
    # Its mount's frame (where the servos are zero): its world rotation about z, and the moving body's world position there.
    mount_yaw: float
    start: tuple[float, float, float]
    start_yaw: float
    # Whether the robot's root body is the one the servos move (else it is the still anchor they move off).
    root_moves: bool
    root_pose: tuple[float, ...]
    # The body the turn moves (its prim path), and its rotation (x, y, z, w) from the box's, which the world turns about z alone.
    moving: str
    tilt: tuple[float, float, float, float]
    # Its root body's and the slides' bodies (prim paths).
    root: str
    slides: tuple[str, str]


class DimSimBackend:
    def __init__(
        self,
        usd: "UsdModel",
        simulated: Iterable[SimulatedRobot] = (),
        *,
        timestep: float,
        speed: float,
        max_burst_seconds: float,
        realtime_cpu_share: float | None = None,
    ) -> None:
        from dimos.utils.usd_utils.pxr import layer_from, load_pxr

        self._pxr = pxr = load_pxr()
        self._shapes: tuple[Path, bool] | None = None
        self._timestep = timestep
        self._speed = speed
        self._max_burst_steps = max(1, int(max_burst_seconds / timestep))
        self._stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "a scene", usd.asset_root))
        self._robots = list(simulated)
        robot_ids = [robot.robot_id for robot in self._robots]
        bodies, meshes = stage_bodies(pxr, self._stage, exclude=robot_ids)
        self._time = 0.0
        self._pending: list[Action] = []
        self._lock = Lock()
        self._frame_lock = Lock()
        self.world = WorldWriter()
        self._known: set[str] = set()
        self._moved: dict[str, Any] = {}
        robots = {robot.robot_id: self._robot(robot) for robot in self._robots}
        self._servos = {robot_id: servos for robot_id, (servos, _) in robots.items()}
        # Each robot's servo velocities as last commanded, held until the next command.
        self._commanded = {robot_id: [0.0, 0.0, 0.0] for robot_id in robot_ids}
        # Each entity's pose and velocity as last sent, and each robot's servo rows.
        self._sent: dict[str, NDArray[np.float64]] = {}
        self._sent_joints: dict[str, NDArray[np.float64]] = {}
        self._refusals: list[tuple[str, str]] = []
        self._world = subprocess.Popen(
            [
                ensure_deno(),
                "run",
                "--quiet",
                "--allow-read",
                "--allow-env",
                # For the real-time scheduling it asks its stepping thread for (libSystem, libc).
                "--allow-ffi",
                "--config",
                str(WORLD_DIR / "deno.json"),
                str(WORLD_DIR / "world.ts"),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        # The links (bodies the turn moves) a sensor rides, which the world reports as entities: each robot's that was asked for.
        self._links: dict[str, str] = {}
        built = self._call(
            {
                "op": "init",
                "timestep": timestep,
                "bodies": bodies,
                "meshes": meshes,
                "robots": [box for _, box in robots.values()],
                # The wall period and share of it the world's thread computes under real-time scheduling; None leaves it normal.
                "realtime": None
                if realtime_cpu_share is None
                else [timestep / speed, realtime_cpu_share],
            }
        )
        logger.info(f"sim2: the dimsim world's stepping thread's scheduling: {built['scheduling']}")
        self._publish(built)
        self._announce([float(g) for g in built["gravity"]])
        # The wall (monotonic) time the next step's world time falls due at.
        self._next_step_at = time.monotonic() + self.timestep
        self._usd = usd
        # The world's shapes for its native sensors, compiled (or read from the cache) off the world's own clock.
        Thread(target=self._write_shapes, name="dimsim shapes", daemon=True).start()

    @property
    def timestep(self) -> float:
        """Wall seconds between steps at this speed."""
        return self._timestep / self._speed

    def snapshot(self) -> dict[str, Any]:
        with self._frame_lock:
            return self.world.snapshot()

    def frame_on_body(self, frame: str) -> tuple[str, list[float]]:
        """The entity whose body holds tf frame ``frame`` (a prim of a robot) fixed, and where the frame sits on that body (x, y, z, qx, qy, qz, qw): the robot's still root, or the body its turn moves, which the world then reports as an entity of its own. The world moves only the servos' bodies, so every other body of the robot rides the turned one where its USD places it."""
        pxr = self._pxr
        robot_id, prim = self._frame_prim(frame)
        servos = self._servos[robot_id]
        body = rigid_body(pxr, prim)
        path = body.GetPath().pathString if body is not None else servos.moving
        if path in servos.slides:
            raise ValueError(
                f"{frame!r} rides a slide of {robot_id!r}'s servos, which no entity reports"
            )
        carrier = servos.root if path == servos.root else servos.moving
        at = pxr.Usd.TimeCode.Default()
        placed = pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(at)
        held = self._stage.GetPrimAtPath(carrier)
        on_body = _matrix_pose(
            pxr, placed * pxr.UsdGeom.Xformable(held).ComputeLocalToWorldTransform(at).GetInverse()
        )
        if carrier == servos.root or servos.root_moves:
            return robot_id, on_body
        link = f"{robot_id}/{held.GetName()}"
        if link in self.world.ids and self._links.get(link) != robot_id:
            raise ValueError(f"{frame!r} rides {link!r}, which already names another entity")
        with self._lock:
            self._links[link] = robot_id
        return link, on_body

    def _frame_prim(self, frame: str) -> tuple[str, Any]:
        """The robot and prim a tf frame names: its frames are its prims under its namespace."""
        owned = {
            p.GetPath().pathString.lstrip("/"): (robot.robot_id, p)
            for robot in self._robots
            for p in self._stage.Traverse()
            if f"/{robot.robot_id}/" in f"{p.GetPath().pathString}/"
            and p.IsA(self._pxr.UsdGeom.Xformable)
        }
        return owned[resolve(owned, frame)]

    @property
    def next_step_at(self) -> float:
        """The monotonic time the next step falls due at, which the stepping loop sleeps until."""
        return self._next_step_at

    def step(self) -> WorldObservations:
        """Take every step that has fallen due (at ``speed``), at most ``max_burst_seconds`` of them at once."""
        self._apply_pending()
        now = time.monotonic()
        steps = 0
        while self._next_step_at <= now and steps < self._max_burst_steps:
            steps += 1
            self._next_step_at += self.timestep
        if self._next_step_at <= now:
            # Behind by more than a burst: the rest is dropped and the world's time is now again.
            self._next_step_at = now + self.timestep
            self.world.rebase(self._time + steps * self._timestep)
        if steps < 1:
            return self.frame()
        return self._advance(steps)

    def restart_clock(self) -> None:
        """Count real time from now, so the wait before the first step costs no world time."""
        self._next_step_at = time.monotonic() + self.timestep
        self.world.rebase(self._time)

    def apply(self, actions: Sequence[Action]) -> None:
        with self._lock:
            self._pending.extend(actions)

    def _write_shapes(self) -> None:
        """Name the world's shapes file on its world entity, as the MuJoCo world compiles it from the same scene and robots."""
        from dimos.packages.sim2.modules.view_sensor.world_model import scene_shapes
        from dimos.packages.sim2.modules.view_sensor.world_shapes import SHAPES

        try:
            shapes = scene_shapes(self._usd, self._robots)
        except Exception:
            logger.exception(
                "sim2: compiling the dimsim world's shapes failed, so no native sensor reads this world"
            )
            return
        with self._frame_lock:
            self._shapes = shapes
            self.world.set("world", SHAPES, str(shapes[0]))

    def close(self) -> None:
        if self._shapes is not None and self._shapes[1]:
            self._shapes[0].unlink(missing_ok=True)
        if not hasattr(self, "_world"):
            return
        if self._world.poll() is None:
            self._world.kill()
            self._world.wait()
        for pipe in (self._world.stdin, self._world.stdout):
            if pipe is not None:
                pipe.close()

    def __del__(self) -> None:
        self.close()

    def _advance(self, steps: int) -> WorldObservations:
        self._publish(self._call({"op": "step", "steps": steps}))
        return self.frame()

    def _call(self, request: dict[str, Any]) -> dict[str, Any]:
        assert self._world.stdin is not None and self._world.stdout is not None
        self._world.stdin.write(json.dumps(request) + "\n")
        self._world.stdin.flush()
        line = self._world.stdout.readline()
        if not line:
            raise RuntimeError(f"the dimsim world exited ({self._world.poll()})")
        reply: dict[str, Any] = json.loads(line)
        if "error" in reply:
            raise ValueError(reply["error"])
        return reply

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

    def _apply(self, action: Action) -> None:
        match action:
            case JointCommand():
                self._command_servos(action)
            case CborKeyValueCommand(entity, key, value):
                self.world.set(entity, key, value)

    def _command_servos(self, command: JointCommand) -> None:
        servos = self._servos.get(command.entity)
        if servos is None:
            raise KeyError(f"{command.entity!r} is no robot of this world")
        unknown = set(command.names) - set(servos.names)
        if unknown or command.velocity is None or command.position is not None:
            raise ValueError(
                f"the dimsim world moves a robot only by the velocity of its servos "
                f"{servos.names}, and this asks for {sorted(unknown) or 'a position'}"
            )
        if command.kp is not None and any(command.kp):
            raise ValueError("the dimsim world tracks a servo's velocity exactly, so it has no kp")
        held = self._commanded[command.entity]
        for name, value in zip(command.names, command.velocity, strict=True):
            held[servos.names.index(name)] = float(value)
        # The x and y servos slide along the mount's axes; the world takes world axes.
        vx, vy, wz = held
        cos, sin = math.cos(servos.mount_yaw), math.sin(servos.mount_yaw)
        self._call(
            {
                "op": "velocity",
                "entity": command.entity,
                "linear": [vx * cos - vy * sin, vx * sin + vy * cos, 0.0],
                "angular": [0.0, 0.0, wz],
            }
        )

    def _publish(self, state: dict[str, Any]) -> None:
        self._time = float(state.get("time", self._time))
        with self._lock:
            self._moved.update(state["entities"])

    def _announce(self, gravity: list[float]) -> None:
        """Name every entity once; a listener that missed it asks the world for its ``snapshot()``."""
        world = self.world
        world.add("world", backend="dimsim", **{GRAVITY: gravity})
        for robot in self._robots:
            announced = {} if robot.odom_frame is None else {ODOM_FRAME: robot.odom_frame}
            world.add(robot.robot_id, **{ROBOT: True}, **announced)
            for name in self._servos[robot.robot_id].names:
                world.add(f"{robot.robot_id}/{name}")
        self._known = set(world.ids)

    def frame(self) -> WorldObservations:
        with self._frame_lock:
            return self._frame()

    def _frame(self) -> WorldObservations:
        world = self.world
        with self._lock:
            moved, self._moved = self._moved, {}
        for name, entity in moved.items():
            servos = self._servos.get(name)
            if servos is not None:
                self._send_robot(name, servos, entity)
                continue
            if name not in self._known:
                world.add(name)
                self._known.add(name)
            self._send(
                name, [*entity["pos"], *entity["quat"]], entity["velocity"], entity["acceleration"]
            )
        for target, reason in self._refusals:
            world.set(target if target in world.ids else "world", REFUSED, {"reason": reason})
        self._refusals.clear()
        return world.end_frame(self._time)

    def _send_robot(self, robot_id: str, servos: PlanarServos, entity: dict[str, Any]) -> None:
        """A robot as the world has it: its root body, and its servos read off where its moving body has got to."""
        # The moving body is where the box is, turned from it by its tilt.
        pose = [*entity["pos"], *_multiply(entity["quat"], servos.tilt)]
        if servos.root_moves:
            self._send(robot_id, pose, entity["velocity"], entity["acceleration"])
        else:
            self._send(robot_id, servos.root_pose, STILL, STILL)
        with self._lock:
            links = [link for link, owner in self._links.items() if owner == robot_id]
        for link in links:
            if link not in self._known:
                self.world.add(link)
                self._known.add(link)
            self._send(link, pose, entity["velocity"], entity["acceleration"])
        cos, sin = math.cos(servos.mount_yaw), math.sin(servos.mount_yaw)
        dx, dy = (entity["pos"][i] - servos.start[i] for i in range(2))
        vx, vy, _vz, _wx, _wy, wz = entity["velocity"]
        rows = np.array(
            [
                [dx * cos + dy * sin, vx * cos + vy * sin],
                [-dx * sin + dy * cos, -vx * sin + vy * cos],
                [entity["yaw"] - servos.start_yaw, wz],
            ]
        )
        sent = self._sent_joints.get(robot_id)
        if sent is not None and np.array_equal(sent, rows):
            return
        for name, (position, velocity) in zip(servos.names, rows, strict=True):
            self.world.joint(f"{robot_id}/{name}", float(position), float(velocity), 0.0)
        self._sent_joints[robot_id] = rows

    def _send(
        self,
        name: str,
        pose: Sequence[float],
        velocity: Sequence[float],
        acceleration: Sequence[float],
    ) -> None:
        # A body is sent when it moved or its velocity changed, so the last one sent of a body that stopped is still.
        state = np.array([*pose, *velocity], dtype=float)
        sent = self._sent.get(name)
        if sent is None or not np.array_equal(sent, state):
            self.world.body_state(name, pose, velocity, acceleration)
            self._sent[name] = state

    def _robot(self, robot: SimulatedRobot) -> tuple[PlanarServos, dict[str, Any]]:
        """The robot's servos, and the box the world moves for it: its colliders' bound, placed and turned (about z) as its moving body is."""
        pxr, stage = self._pxr, self._stage
        owned = f"/{robot.robot_id}/"
        prims = [p for p in stage.Traverse() if owned in f"{p.GetPath().pathString}/"]
        bodies = {p.GetPath().pathString: p for p in prims if p.HasAPI(pxr.UsdPhysics.RigidBodyAPI)}
        if not bodies:
            raise KeyError(
                f"{robot.robot_id}: no rigid body of it in the world; a robot is grafted into the "
                f"world by mounting it, so mount it onto a frame of the scene"
            )
        # Its frames are under its namespace on tf; its prims are named as its own layer names them.
        root = bodies[resolve(bodies, robot.model.root_link.rpartition("/")[2])]
        x, y, yaw, moving = _planar_joints(pxr, robot.robot_id, prims)
        at = pxr.Usd.TimeCode.Default()
        placed = pxr.UsdGeom.Xformable(moving).ComputeLocalToWorldTransform(at)
        mount = _joint_frame(pxr, x)
        inverse = placed.GetInverse()
        cache = pxr.UsdGeom.BBoxCache(at, PURPOSES)
        colliders = [p for p in prims if p.HasAPI(pxr.UsdPhysics.CollisionAPI)]
        shaped = colliders or [p for p in prims if not is_guide(pxr, p)]
        corners = []
        for prim in shaped:
            if not prim.IsA(pxr.UsdGeom.Gprim):
                continue
            aligned = cache.ComputeWorldBound(prim).Transform(inverse).ComputeAlignedRange()
            if not aligned.IsEmpty():
                corners += [np.array(aligned.GetMin()), np.array(aligned.GetMax())]
        if not corners:
            raise ValueError(f"{robot.robot_id}: it has no geometry to be the size of")
        low, high = np.min(corners, axis=0), np.max(corners, axis=0)
        x_start, y_start, z_start = (float(v) for v in placed.ExtractTranslation())
        start = (x_start, y_start, z_start)
        start_yaw = _yaw(pxr, placed)
        servos = PlanarServos(
            names=(x.GetName(), y.GetName(), yaw.GetName()),
            mount_yaw=_yaw(pxr, mount),
            start=start,
            start_yaw=start_yaw,
            root_moves=root == moving,
            root_pose=_pose(pxr, root),
            moving=moving.GetPath().pathString,
            tilt=_matrix_pose(pxr, placed * _yaw_matrix(pxr, start, start_yaw).GetInverse())[3:],  # type: ignore[arg-type]
            root=root.GetPath().pathString,
            slides=tuple(_joint_body1(x, y)),  # type: ignore[arg-type]
        )
        box = {
            "id": robot.robot_id,
            "pos": list(start),
            "yaw": start_yaw,
            "halfExtents": ((high - low) / 2).tolist(),
            "center": ((high + low) / 2).tolist(),
            "mass": _robot_mass(pxr, prims),
            # With an anchored root, only x, y and yaw are published, so the world keeps its height.
            "planar": root != moving,
        }
        return servos, box


def _joint_body1(*joints: Any) -> list[str]:
    """The bodies the joints move (prim paths)."""
    return [str(next(iter(j.GetRelationship("physics:body1").GetTargets()), "")) for j in joints]


def _yaw_matrix(pxr: Any, position: Sequence[float], yaw: float) -> Any:
    """A pose turned ``yaw`` about z at ``position``, as the world places a robot's box."""
    turned = pxr.Gf.Matrix4d().SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
    return turned * pxr.Gf.Matrix4d().SetTranslate(pxr.Gf.Vec3d(*position))


def _matrix_pose(pxr: Any, matrix: Any) -> list[float]:
    """A rigid transform's x, y, z, qx, qy, qz, qw."""
    placed = pxr.Gf.Transform(matrix)
    quat = placed.GetRotation().GetQuat()
    return [
        *(float(v) for v in placed.GetTranslation()),
        *(float(v) for v in quat.GetImaginary()),
        float(quat.GetReal()),
    ]


def _multiply(a: Sequence[float], b: Sequence[float]) -> list[float]:
    """The rotation ``a`` then ``b`` in ``a``'s frame, both x, y, z, w."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def _planar_joints(pxr: Any, robot_id: str, prims: Sequence[Any]) -> tuple[Any, Any, Any, Any]:
    """A robot's slide along x, its slide along y and its turn about z, and the body the turn moves."""
    found: dict[str, Any] = {}
    for prim in prims:
        if prim.IsA(pxr.UsdPhysics.PrismaticJoint):
            axis = str(pxr.UsdPhysics.PrismaticJoint(prim).GetAxisAttr().Get())
            found.setdefault(axis.lower(), prim)
        elif prim.IsA(pxr.UsdPhysics.RevoluteJoint):
            if str(pxr.UsdPhysics.RevoluteJoint(prim).GetAxisAttr().Get()) == "Z":
                found.setdefault("yaw", prim)
    missing = [kind for kind in ("x", "y", "yaw") if kind not in found]
    if missing:
        raise ValueError(
            f"{robot_id}: the dimsim world moves a robot on three servos, a prismatic joint along "
            f"X, one along Y and a revolute about Z, and it lacks {missing}"
        )
    targets = pxr.UsdPhysics.Joint(found["yaw"]).GetBody1Rel().GetTargets()
    moving = found["yaw"].GetStage().GetPrimAtPath(targets[0]) if targets else None
    if moving is None or not moving.IsValid():
        raise ValueError(f"{robot_id}: its yaw joint {found['yaw'].GetPath()} turns no body")
    return found["x"], found["y"], found["yaw"], moving


def _joint_frame(pxr: Any, joint: Any) -> Any:
    """Where a joint's body0 holds it, in the world."""
    joined = pxr.UsdPhysics.Joint(joint)
    targets = joined.GetBody0Rel().GetTargets()
    at = pxr.Usd.TimeCode.Default()
    body = joint.GetStage().GetPrimAtPath(targets[0]) if targets else None
    world = (
        pxr.UsdGeom.Xformable(body).ComputeLocalToWorldTransform(at)
        if body is not None and body.IsValid()
        else pxr.Gf.Matrix4d(1.0)
    )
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
    return tuple(
        _matrix_pose(
            pxr,
            pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default()),
        )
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
