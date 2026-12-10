#!/usr/bin/env python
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

"""Habitat-sim native: drives a scene from Twist, publishes dimos messages on zenoh.

Runs under python 3.9 in its own env, so: no dimos imports, no 3.10+ syntax
(``test_server.py`` enforces both). setup.py's generated dimos/msgs/raw provides the encoders.

Reads one JSON line on stdin: ``topics`` (port -> zenoh key), ``config``, ``session``.
"""

from __future__ import annotations

from collections.abc import Sequence
from enum import Enum
import importlib.util
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
import types
from typing import Any, NamedTuple

import cbor2
import numpy as np
import numpy.typing as npt
import zenoh

# setup.py's generated dimos/msgs/raw, without running dimos/__init__.py (it needs python 3.10+).
_DIMOS_DIR = Path(__file__).resolve().parents[2]
if "dimos" not in sys.modules:
    # An empty dimos package; dimos.msgs and dimos.msgs.raw below it import as plain folders.
    sys.modules["dimos"] = types.ModuleType("dimos")
    sys.modules["dimos"].__path__ = [str(_DIMOS_DIR)]

from dimos.msgs.raw.geometry_msgs.Pose import Pose as LCMPose
from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.raw.geometry_msgs.Transform import Transform
from dimos.msgs.raw.geometry_msgs.TransformStamped import TransformStamped
from dimos.msgs.raw.geometry_msgs.Twist import Twist as LCMTwist
from dimos.msgs.raw.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.nav_msgs.Odometry import Odometry as LCMOdometry
from dimos.msgs.raw.sensor_msgs.CameraInfo import CameraInfo as LCMCameraInfo
from dimos.msgs.raw.sensor_msgs.Image import Image as LCMImage
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2 as LCMPointCloud2
from dimos.msgs.raw.sensor_msgs.PointField import PointField
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.tf2_msgs.TFMessage import TFMessage as LCMTFMessage
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.raw.vision_msgs.Detection3D import Detection3D
from dimos.msgs.raw.vision_msgs.Detection3DArray import Detection3DArray as LCMDetection3DArray
from dimos.msgs.raw.vision_msgs.ObjectHypothesis import ObjectHypothesis
from dimos.msgs.raw.vision_msgs.ObjectHypothesisWithPose import ObjectHypothesisWithPose

_spec = importlib.util.spec_from_file_location(
    "_habitat_frames", Path(__file__).parent / "frames.py"
)
assert _spec is not None and _spec.loader is not None
frames = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(frames)


def log(msg: str) -> None:
    """stdout: NativeModule logs it as INFO."""
    sys.stdout.write(f"[habitat] {msg}\n")
    sys.stdout.flush()


def warn(msg: str) -> None:
    """stderr: NativeModule logs it as WARNING."""
    sys.stderr.write(f"[habitat] {msg}\n")
    sys.stderr.flush()


def _stamp(header: Header, ts: float) -> None:
    header.seq = 0
    header.stamp.sec = int(ts)
    header.stamp.nsec = int((ts - int(ts)) * 1e9)


def image_msg(array: np.ndarray, encoding: str, frame_id: str, ts: float) -> bytes:
    m = LCMImage()
    m.header = Header()
    _stamp(m.header, ts)
    m.header.frame_id = frame_id
    m.height, m.width = int(array.shape[0]), int(array.shape[1])
    m.encoding = encoding
    m.is_bigendian = False
    channels = 1 if array.ndim == 2 else array.shape[2]
    m.step = m.width * array.dtype.itemsize * channels
    view = memoryview(np.ascontiguousarray(array)).cast("B")
    m.data_length = len(view)
    m.data = view
    return bytes(m.lcm_encode())


def camera_info_msg(k: dict[str, float], frame_id: str, ts: float) -> bytes:
    m = LCMCameraInfo()
    m.header = Header()
    _stamp(m.header, ts)
    m.header.frame_id = frame_id
    m.width, m.height = int(k["width"]), int(k["height"])
    m.distortion_model = "plumb_bob"
    m.D = [0.0] * 5
    m.D_length = 5
    fx, fy, cx, cy = k["fx"], k["fy"], k["cx"], k["cy"]
    m.K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    m.P = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    m.binning_x = m.binning_y = 0
    return bytes(m.lcm_encode())


def _xyzrgb_fields() -> list[Any]:
    fields = []
    for i, name in enumerate(["x", "y", "z"]):
        f = PointField()
        f.name, f.offset, f.datatype, f.count = name, i * 4, 7, 1
        fields.append(f)
    f = PointField()
    f.name, f.offset, f.datatype, f.count = "rgb", 12, 7, 1
    fields.append(f)
    return fields


def cloud_msg(points: np.ndarray, colors: np.ndarray, frame_id: str, ts: float) -> bytes:
    """xyz + packed-rgb PointCloud2, matching dimos PointCloud2.lcm_encode's layout."""
    m = LCMPointCloud2()
    m.header = Header()
    _stamp(m.header, ts)
    m.header.frame_id = frame_id
    m.fields = _xyzrgb_fields()
    m.fields_length = 4
    m.point_step = 16
    m.is_bigendian = False
    m.is_dense = True
    m.height = 1
    m.width = len(points)
    if len(points) == 0:
        m.height = 0
        m.row_step = 0
        m.data_length = 0
        m.data = b""
        return bytes(m.lcm_encode())

    # ROS convention: rgb is a float32 whose bytes are [padding, r, g, b].
    rgb_u32 = (
        (colors[:, 0].astype(np.uint32) << 16)
        | (colors[:, 1].astype(np.uint32) << 8)
        | colors[:, 2].astype(np.uint32)
    )
    data = np.column_stack([points.astype(np.float32), rgb_u32.view(np.float32)]).astype(np.float32)
    view = memoryview(np.ascontiguousarray(data)).cast("B")
    m.row_step = m.point_step * m.width
    m.data_length = len(view)
    m.data = view
    return bytes(m.lcm_encode())


def odometry_msg(
    position: np.ndarray,
    quat_xyzw: np.ndarray,
    twist: tuple[float, float, float],
    frame_id: str,
    child_frame_id: str,
    ts: float,
) -> bytes:
    m = LCMOdometry()
    m.header = Header()
    _stamp(m.header, ts)
    m.header.frame_id = frame_id
    m.child_frame_id = child_frame_id
    p = m.pose.pose.position
    p.x, p.y, p.z = [float(v) for v in position]
    q = m.pose.pose.orientation
    q.x, q.y, q.z, q.w = [float(v) for v in quat_xyzw]
    m.pose.covariance = [0.0] * 36
    m.twist.twist.linear.x = float(twist[0])
    m.twist.twist.linear.y = float(twist[1])
    m.twist.twist.angular.z = float(twist[2])
    m.twist.covariance = [0.0] * 36
    return bytes(m.lcm_encode())


def tf_msg(links: list[tuple[str, str, Any, Any]], ts: float) -> bytes:
    """links: (parent, child, translation xyz, rotation xyzw)."""
    m = LCMTFMessage()
    out = []
    for parent, child, xyz, quat in links:
        t = TransformStamped()
        # Fresh nested messages: the generated bindings share defaults across instances.
        t.header = Header()
        _stamp(t.header, ts)
        t.header.frame_id = parent
        t.child_frame_id = child
        transform = Transform()
        transform.translation = Vector3()
        transform.rotation = Quaternion()
        (transform.translation.x, transform.translation.y, transform.translation.z) = (
            float(v) for v in xyz
        )
        (
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w,
        ) = (float(v) for v in quat)
        t.transform = transform
        out.append(t)
    m.transforms = out
    m.transforms_length = len(out)
    return bytes(m.lcm_encode())


def _pixels(
    depth: np.ndarray, k: dict[str, float], trunc: float, stride: int
) -> tuple[np.ndarray, np.ndarray]:
    """Valid depth pixels as points in the camera optical frame, plus the mask that picked them."""
    d = depth[::stride, ::stride]
    fx, fy = k["fx"] / stride, k["fy"] / stride
    cx, cy = k["cx"] / stride, k["cy"] / stride
    h, w = d.shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    valid = np.isfinite(d) & (d > 0.0) & (d < trunc)
    z = d[valid]
    return np.stack([(u[valid] - cx) * z / fx, (v[valid] - cy) * z / fy, z], axis=1), valid


def unproject(
    depth: np.ndarray, rgb: np.ndarray, k: dict[str, float], trunc: float, stride: int
) -> tuple[np.ndarray, np.ndarray]:
    """Depth + colour to points in the camera optical frame (x right, y down, z fwd)."""
    pts, valid = _pixels(depth, k, trunc, stride)
    return pts.astype(np.float32), rgb[::stride, ::stride][valid].astype(np.uint8)


# Scene structure is not a navigation target.
STRUCTURE = frozenset({"", "unknown", "wall", "floor", "ceiling"})

FloatArray = npt.NDArray[np.floating[Any]]


class VisibleObject(NamedTuple):
    label: str
    center: FloatArray  # world frame xyz
    size: FloatArray  # world frame extent xyz


def visible_objects(
    depth: FloatArray,
    semantic: npt.NDArray[np.integer[Any]],
    k: dict[str, float],
    trunc: float,
    stride: int,
    world: FloatArray,
    labels: Sequence[str],
    min_points: int = 20,
) -> list[VisibleObject]:
    """One box per annotated instance in view.

    HM3D annotations carry no object boxes, so a box is the extent of the depth pixels
    the instance covers in this frame. ``world`` is the 4x4 optical-to-world matrix.
    """
    points, valid = _pixels(depth, k, trunc, stride)
    instance_ids = semantic[::stride, ::stride][valid]
    points = points @ world[:3, :3].T + world[:3, 3]
    out: list[VisibleObject] = []
    for instance_id in np.unique(instance_ids):
        label = labels[instance_id] if 0 <= instance_id < len(labels) else ""
        if label in STRUCTURE:
            continue
        hits = points[instance_ids == instance_id]
        if len(hits) < min_points:
            continue
        low, high = hits.min(axis=0), hits.max(axis=0)
        out.append(VisibleObject(label, (low + high) / 2.0, high - low))
    return out


def objects_msg(objects: Sequence[VisibleObject], ts: float) -> bytes:
    m = LCMDetection3DArray()
    m.header = Header()
    _stamp(m.header, ts)
    m.header.frame_id = "world"
    m.detections = []
    for label, center, size in objects:
        # Generated constructors share default nested objects: build every level fresh.
        d = Detection3D()
        d.header = Header()
        _stamp(d.header, ts)
        d.header.frame_id = "world"
        d.results = [
            ObjectHypothesisWithPose(hypothesis=ObjectHypothesis(class_id=label, score=1.0))
        ]
        d.results_length = 1
        cx, cy, cz = (float(v) for v in center)
        sx, sy, sz = (float(v) for v in size)
        d.bbox = BoundingBox3D(
            center=LCMPose(position=Vector3(x=cx, y=cy, z=cz), orientation=Quaternion(w=1.0)),
            size=Vector3(x=sx, y=sy, z=sz),
        )
        m.detections.append(d)
    m.detections_length = len(m.detections)
    return bytes(m.lcm_encode())


class MotionType(str, Enum):
    """habitat_sim.physics.MotionType by name; that enum only exists in the Habitat env."""

    STATIC = "STATIC"
    KINEMATIC = "KINEMATIC"


class HabitatProp(NamedTuple):
    glb_path: str
    """Absolute path."""
    position_ros: tuple[float, float, float]
    """World position of the model's origin."""
    motion_type: MotionType
    """STATIC props are carved out of the navmesh; KINEMATIC ones are not."""


class HabitatHost:
    """Owns the Simulator and applies twist commands against the navmesh."""

    def __init__(self, cfg: dict[str, Any]) -> None:
        import habitat_sim  # type: ignore[import-not-found]

        self.hs = habitat_sim
        self.cfg = cfg
        self.width = int(cfg["width"])
        self.height = int(cfg["height"])
        self.hfov = float(cfg["hfov_deg"])
        self.camera_height = float(cfg["camera_height_m"])
        self.publish_semantic = bool(cfg.get("publish_semantic") or cfg.get("publish_objects"))
        self._sim: Any = None
        self._agent: Any = None
        self.yaw = 0.0
        self._build(cfg["scene_id"])

    def _build(self, scene_id: str) -> None:
        hs = self.hs
        backend = hs.SimulatorConfiguration()
        backend.scene_dataset_config_file = self.cfg["scene_dataset_config"]
        backend.scene_id = scene_id
        backend.enable_physics = False
        backend.random_seed = int(self.cfg.get("seed", 0))

        def cam(uuid: str, sensor_type: Any) -> Any:
            spec = hs.CameraSensorSpec()
            spec.uuid = uuid
            spec.sensor_type = sensor_type
            spec.resolution = [self.height, self.width]
            spec.position = [0.0, self.camera_height, 0.0]
            spec.hfov = self.hfov
            return spec

        specs = [cam("rgb", hs.SensorType.COLOR), cam("depth", hs.SensorType.DEPTH)]
        if self.publish_semantic:
            specs.append(cam("semantic", hs.SensorType.SEMANTIC))

        agent_cfg = hs.agent.AgentConfiguration()
        agent_cfg.sensor_specifications = specs
        # Actions are unused: motion is applied as a twist against the navmesh.
        agent_cfg.action_space = {}

        if self._sim is not None:
            self._sim.close()
        self._sim = hs.Simulator(hs.Configuration(backend, [agent_cfg]))
        self._agent = self._sim.initialize_agent(0)
        self._add_props([HabitatProp(*prop) for prop in self.cfg.get("props", [])])
        self.labels = [
            o.category.name() if o is not None and o.category is not None else ""
            for o in self._sim.semantic_scene.objects
        ]
        self.reset_pose()

    def _add_props(self, props: list[HabitatProp]) -> None:
        """Add props and rebuild the navmesh around the STATIC ones."""
        templates = self._sim.get_object_template_manager()
        objects = self._sim.get_rigid_object_manager()
        for prop in props:
            template = templates.create_new_template(prop.glb_path)
            template.compute_COM_from_shape = False
            obj = objects.add_object_by_template_id(templates.register_template(template))
            if obj is None:
                raise FileNotFoundError(f"Could not load prop: {prop.glb_path}")
            # Static objects cannot be moved, so place first.
            obj.translation = frames.position_to_habitat(prop.position_ros)
            obj.motion_type = getattr(
                self.hs.physics.MotionType, MotionType(prop.motion_type).value
            )
        # Scenes that ship without a navmesh get one either way.
        static = [prop for prop in props if prop.motion_type == MotionType.STATIC]
        if not static and self._sim.pathfinder.is_loaded:
            return
        settings = self.hs.NavMeshSettings()
        settings.include_static_objects = True
        settings.cell_height = settings.cell_size
        if not self._sim.recompute_navmesh(self._sim.pathfinder, settings):
            raise RuntimeError("Could not build a navmesh with the scene's props")

    def reset_pose(self) -> None:
        self._sim.pathfinder.seed(int(self.cfg.get("seed", 0)))
        state = self._agent.get_state()
        position = self.cfg.get("start_position_ros")
        if position is None:
            state.position = self._sim.pathfinder.get_random_navigable_point()
        else:
            point = frames.position_to_habitat(position).astype(np.float32)
            if not np.isfinite(point).all() or not self._sim.pathfinder.is_navigable(point):
                raise ValueError(f"Spawn is not navigable: {position}")
            state.position = point
        self.yaw = math.radians(float(self.cfg.get("start_yaw_deg", 0.0)))
        state.rotation = self.hs.utils.common.quat_from_angle_axis(
            self.yaw, np.array([0.0, 1.0, 0.0])
        )
        self._agent.set_state(state)

    def intrinsics(self) -> dict[str, float]:
        """Pinhole intrinsics implied by hfov; square pixels, centred principal point."""
        fx = (self.width / 2.0) / math.tan(math.radians(self.hfov) / 2.0)
        return {
            "fx": float(fx),
            "fy": float(fx),
            "cx": self.width / 2.0,
            "cy": self.height / 2.0,
            "width": float(self.width),
            "height": float(self.height),
        }

    def step(
        self, vx: float, vy: float, wz: float, dt: float
    ) -> tuple[np.ndarray, float, dict[str, np.ndarray]]:
        """Integrate a twist for dt, sliding along the navmesh, then render."""
        state = self._agent.get_state()
        start = np.asarray(state.position, dtype=np.float64)

        self.yaw = float(np.arctan2(np.sin(self.yaw + wz * dt), np.cos(self.yaw + wz * dt)))
        forward, left = frames.habitat_heading(self.yaw)
        target = start + forward * (vx * dt) + left * (vy * dt)

        # try_step slides along geometry; publish the achieved pose, not the command.
        achieved = np.asarray(self._sim.pathfinder.try_step(start, target), dtype=np.float64)

        state.position = achieved
        state.rotation = self.hs.utils.common.quat_from_angle_axis(
            self.yaw, np.array([0.0, 1.0, 0.0])
        )
        self._agent.set_state(state)

        return frames.position_to_ros(achieved), self.yaw, self._sim.get_sensor_observations()


# Mirrors _ZENOH_KEYS in dimos/protocol/service/zenohservice.py.
_ZENOH_KEYS = {
    "mode": "mode",
    "connect": "connect/endpoints",
    "listen": "listen/endpoints",
    "multicast": "scouting/multicast/enabled",
    "scout_addr": "scouting/multicast/address",
    "interface": "scouting/multicast/interface",
    "gossip": "scouting/gossip/enabled",
    "connect_timeout_ms": "connect/timeout_ms",
    "shm": "transport/shared_memory/enabled",
}
# Empty means zenoh's own default.
_ZENOH_DEFAULTED_WHEN_EMPTY = ("connect", "listen", "scout_addr", "connect_timeout_ms")


def zenoh_session(session: dict[str, Any]) -> Any:
    """Open a zenoh session on the settings NativeModule handed us."""
    if not session.get("mode"):
        # {} is an LCM-transport launch; fail loudly rather than publish into the void.
        warn("no zenoh session on stdin; habitat is zenoh-only (DIMOS_TRANSPORT=zenoh)")
        sys.exit(2)
    cfg = zenoh.Config()
    for name, value in session.items():
        key = _ZENOH_KEYS.get(name)
        if key is None or (not value and name in _ZENOH_DEFAULTED_WHEN_EMPTY):
            continue
        cfg.insert_json5(key, json.dumps(value))
    return zenoh.open(cfg)


class Lifecycle:
    """This module's start and stop rpcs, served and registered on zenoh the way a Rust module does."""

    def __init__(self, z: Any, rpc: dict[str, Any]) -> None:
        self.calls: queue.Queue[tuple[str, Any]] = queue.Queue()
        # Launched without a wrapper: start at once, stop on SIGTERM.
        self.served = "start" in rpc
        if not self.served:
            return
        self._error_encoding = rpc["start"]["error_encoding"]
        self._queryables = [
            z.declare_queryable(
                rpc[hook]["key"],
                lambda query, hook=hook: self.calls.put((hook, query)),
                complete=True,
            )
            for hook in ("start", "stop")
        ]
        register = rpc["register"]
        registration = {"kind": register["kind"], "name": register["name"], "rpcs": []}
        publish_once_heard(z, register["channel"], cbor2.dumps(registration))

    def stop_call(self) -> Any:
        """A pending stop call, or None; a repeated start is answered and dropped."""
        while not self.calls.empty():
            hook, query = self.calls.get()
            if hook == "stop":
                return query
            self.reply(query)
        return None

    def reply(self, query: Any, error: Exception | None = None) -> None:
        # python's call_nowait marks its query with an attachment and wants no reply.
        if query.attachment is None:
            if error is None:
                query.reply(query.key_expr, cbor2.dumps(None))
            else:
                exception = {
                    "type_name": type(error).__name__,
                    "type_module": "builtins",
                    "args": [str(error)],
                    "traceback": f"{type(error).__name__}: {error} (raised in habitat)",
                }
                query.reply_err(cbor2.dumps(exception), encoding=self._error_encoding)
        query.drop()


def publish_once_heard(z: Any, key: str, payload: bytes) -> None:
    """Put once a subscriber is routed: a put made before zenoh routes it is dropped."""
    publisher = z.declare_publisher(key.lstrip("/"))
    heard = threading.Event()
    listener = publisher.declare_matching_listener(
        lambda status: heard.set() if status.matching else None
    )
    if publisher.matching_status.matching:
        heard.set()
    heard.wait()
    publisher.put(payload)
    listener.undeclare()
    publisher.undeclare()


def main() -> None:
    launch = json.loads(sys.stdin.readline())
    topics: dict[str, str] = launch["topics"]
    cfg: dict[str, Any] = launch.get("config") or {}
    session = launch.get("session") or {}

    log(f"topics: {sorted(topics)}")
    z = zenoh_session(session)
    pubs = {name: z.declare_publisher(key) for name, key in topics.items() if name != "cmd_vel"}

    cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "ts": 0.0}

    def on_cmd_vel(sample: Any) -> None:
        try:
            t = LCMTwist.lcm_decode(bytes(sample.payload.to_bytes()))
            cmd["vx"], cmd["vy"], cmd["wz"] = t.linear.x, t.linear.y, t.angular.z
            cmd["ts"] = time.time()
        except Exception as exc:
            warn(f"bad cmd_vel: {exc}")

    if "cmd_vel" in topics:
        z.declare_subscriber(topics["cmd_vel"], on_cmd_vel)

    lifecycle = Lifecycle(z, launch.get("rpc") or {})
    start = lifecycle.calls.get() if lifecycle.served else None
    if start is not None and start[0] == "stop":
        # Stopped before it started: nothing to stop.
        lifecycle.reply(start[1])
        return
    try:
        host = HabitatHost(cfg)
    except Exception as exc:
        if start is not None:
            lifecycle.reply(start[1], exc)
        raise
    if start is not None:
        lifecycle.reply(start[1])
    k = host.intrinsics()
    log("ready: {} fx={:.1f}".format(cfg.get("scene_id"), k["fx"]))

    dt = 1.0 / float(cfg.get("sim_rate_hz", 10.0))
    stride = int(cfg.get("scan_stride", 2))
    trunc = float(cfg.get("max_depth_m", 5.0))
    cam_h = float(cfg.get("camera_height_m", 0.45))
    scan_enabled = bool(cfg.get("publish_scan", True))
    scan_frame = str(cfg.get("scan_frame", "world"))
    optical = frames.optical_to_body_matrix()

    def put(name: str, payload: bytes) -> None:
        pub = pubs.get(name)
        if pub is not None:
            pub.put(payload)

    timeout = float(cfg.get("cmd_vel_timeout_s", 0.2))
    objects_enabled = bool(cfg.get("publish_objects")) and "objects" in pubs
    objects_period = 1.0 / float(cfg.get("objects_hz", 1.0))
    next_objects = 0.0
    prev: tuple[np.ndarray, float, float] | None = None
    next_tick = last = time.time()
    while True:
        stop = lifecycle.stop_call()
        if stop is not None:
            lifecycle.reply(stop)
            return
        now = time.time()
        # Integrate real elapsed time (clamped): a fixed dt under-drives on overrun.
        step_dt = min(now - last, 2.0 * dt)
        last = now
        if now - cmd["ts"] > timeout:
            vx = vy = wz = 0.0
        else:
            vx, vy, wz = cmd["vx"], cmd["vy"], cmd["wz"]
        position, yaw, obs = host.step(vx, vy, wz, step_dt)
        now = time.time()

        rgb = np.ascontiguousarray(obs["rgb"][:, :, :3])
        depth = np.ascontiguousarray(obs["depth"].astype(np.float32))
        put("color_image", image_msg(rgb, "rgb8", "camera_optical", now))
        put("depth_image", image_msg(depth, "32FC1", "camera_optical", now))
        put("camera_info", camera_info_msg(k, "camera_optical", now))
        if "semantic" in obs:
            put(
                "semantic_image",
                image_msg(
                    np.ascontiguousarray(obs["semantic"].astype(np.uint16)),
                    "16UC1",
                    "camera_optical",
                    now,
                ),
            )

        quat = np.array([0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)])

        # Achieved velocity, not the command: try_step slides along walls.
        if prev is None:
            vel = (0.0, 0.0, 0.0)
        else:
            p0, y0, t0 = prev
            span = max(now - t0, 1e-6)
            d = position - p0
            c, s = math.cos(y0), math.sin(y0)
            vel = (
                float((c * d[0] + s * d[1]) / span),
                float((-s * d[0] + c * d[1]) / span),
                float(math.atan2(math.sin(yaw - y0), math.cos(yaw - y0)) / span),
            )
        prev = (position.copy(), yaw, now)

        put("odometry", odometry_msg(position, quat, vel, "world", "base_link", now))
        if objects_enabled and "semantic" in obs and now >= next_objects:
            world = frames.pose_matrix(position + np.array([0.0, 0.0, cam_h]), yaw) @ optical
            put(
                "objects",
                objects_msg(
                    visible_objects(depth, obs["semantic"], k, trunc, stride, world, host.labels),
                    now,
                ),
            )
            next_objects = now + objects_period
        put(
            "tf",
            tf_msg(
                [
                    ("world", "base_link", position, quat),
                    ("base_link", "camera", (0.0, 0.0, cam_h), (0.0, 0.0, 0.0, 1.0)),
                    # A pinhole looks down +z; in the body frame that is up.
                    ("camera", "camera_optical", (0.0, 0.0, 0.0), frames.OPTICAL_QUAT_XYZW),
                ],
                now,
            ),
        )

        if scan_enabled and "registered_scan" in pubs:
            pts, colors = unproject(depth, rgb, k, trunc, stride)
            if scan_frame == "world":
                world = frames.pose_matrix(position + np.array([0.0, 0.0, cam_h]), yaw) @ optical
                pts = pts @ world[:3, :3].T + world[:3, 3]
            put("registered_scan", cloud_msg(pts, colors, scan_frame, now))

        # Anchored schedule; re-anchor after a stall instead of catching up.
        next_tick += dt
        if next_tick < time.time() - dt:
            next_tick = time.time()
        time.sleep(max(0.0, next_tick - time.time()))


if __name__ == "__main__":
    main()
