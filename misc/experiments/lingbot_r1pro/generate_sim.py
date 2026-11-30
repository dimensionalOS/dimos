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

"""Deterministic geometry experiment using pinned Sim2 sensor backends.

This is a prescribed, instantaneous sensor trajectory, not robot dynamics or
an R1 digital twin. Ground truth stays in a separate evaluator-only directory.
"""

import argparse
import hashlib
import json
from pathlib import Path
import time
from typing import Any

import cv2
from dimos_lcm.common_msgs import SampleHeader
from dimos_lcm.sim_msgs import WorldState
import numpy as np
from numpy.typing import NDArray
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.lidar.mid360 import Mid360Scan
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.utils.data import LfsPath


def build_scene(path: Path) -> tuple[UsdModel, list[dict[str, Any]]]:
    stage = Usd.Stage.CreateNew(str(path))
    world = UsdGeom.Xform.Define(stage, "/world")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    boxes = []

    def cube(
        name: str, center: Any, size: Any, color: Any, parent: str = "/world", truth: bool = True
    ) -> Any:
        obj = UsdGeom.Cube.Define(stage, parent + "/" + name)
        obj.CreateSizeAttr(1.0)
        obj.AddTranslateOp().Set(Gf.Vec3d(*center))
        obj.AddScaleOp().Set(Gf.Vec3f(*size))
        obj.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
        if truth:
            boxes.append(dict(name=name, center=center, size=size))
        return obj

    # A real 0.9 x 0.9 m floor opening with bottom 0.7 m below the floor.
    for name, center, size in [
        ("floor_left", (-0.9, 0, -0.10), (4.2, 8, 0.2)),
        ("floor_right", (4.55, 0, -0.10), (4.9, 8, 0.2)),
        ("floor_top", (1.65, 2.225, -0.10), (0.9, 3.55, 0.2)),
        ("floor_bottom", (1.65, -2.225, -0.10), (0.9, 3.55, 0.2)),
        ("pit_bottom", (1.65, 0, -0.75), (0.9, 0.9, 0.1)),
        ("wall_front", (7.05, 0, 1.5), (0.1, 8, 3)),
        ("wall_back", (-3.05, 0, 1.5), (0.1, 8, 3)),
        ("wall_left", (2, 4.05, 1.5), (10, 0.1, 3)),
        ("wall_right", (2, -4.05, 1.5), (10, 0.1, 3)),
    ]:
        cube(name, center, size, (0.60, 0.61, 0.65))
    # Thin floor markings add visual features without filling the opening.
    rng = np.random.default_rng(42)
    for ix, x in enumerate(np.arange(-2.75, 6.8, 0.5)):
        for iy, y in enumerate(np.arange(-3.75, 3.8, 0.5)):
            if 0.95 < x < 2.35 and -0.7 < y < 0.7:
                continue
            cube(
                f"tile_{ix}_{iy}",
                (float(x), float(y), 0),
                (0.47, 0.47, 0.004),
                tuple(rng.uniform(0.25, 0.65, 3)),
                truth=False,
            )
    for name, center, size, color in [
        ("low_box", (3, 1, 0.10), (0.6, 0.7, 0.2), (0.7, 0.3, 0.15)),
        ("thin_leg", (2.8, -0.9, 0.45), (0.05, 0.05, 0.9), (0.1, 0.2, 0.5)),
        ("step", (4, -1.6, 0.09), (1.2, 0.8, 0.18), (0.3, 0.4, 0.45)),
        ("cabinet", (5, 2.8, 0.9), (1, 0.5, 1.8), (0.2, 0.4, 0.6)),
    ]:
        cube(name, center, size, color)
    for i in range(12):
        cube(
            f"wall_feature_{i}",
            (6.98, -3.4 + i * 0.6, 0.5 + (i % 3) * 0.65),
            (0.02, 0.38, 0.4),
            tuple(rng.uniform(0.1, 0.8, 3)),
        )
    for name, xyz in [("rig", (-1, 0, 0)), ("moving", (2.6, 0, 0.35))]:
        body = UsdGeom.Xform.Define(stage, "/world/" + name)
        body.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
        mass.CreateMassAttr(10.0)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1, 0.1, 0.1))
    cube("obstacle", (0, 0, 0), (0.5, 0.5, 0.7), (0.8, 0.25, 0.08), "/world/moving", False)
    # Optical frame X right, Y down, Z forward; downward pitch 25 degrees.
    camera = UsdGeom.Xform.Define(stage, "/world/rig/camera")
    camera.AddTranslateOp().Set(Gf.Vec3d(0.1, 0, 1.5))
    base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0.0]])
    q = Rotation.from_matrix(
        Rotation.from_euler("y", 25, degrees=True).as_matrix() @ base
    ).as_quat()
    camera.AddOrientOp().Set(Gf.Quatf(float(q[3]), Gf.Vec3f(*q[:3])))
    lidar = UsdGeom.Xform.Define(stage, "/world/rig/lidar")
    lidar.AddTranslateOp().Set(Gf.Vec3d(0.15711, 0.21215, 0.29465))
    # Massless mount bodies must be retained by the USD importer.
    for obj in [camera, lidar]:
        UsdPhysics.RigidBodyAPI.Apply(obj.GetPrim())
        joint = UsdPhysics.FixedJoint.Define(stage, str(obj.GetPath()) + "_joint")
        joint.CreateBody0Rel().SetTargets(["/world/rig"])
        joint.CreateBody1Rel().SetTargets([obj.GetPath()])
    stage.GetRootLayer().Save()
    return UsdModel.from_file(path), boxes


def matrix(pose: Any) -> NDArray[np.float64]:
    p, q = pose.position, pose.orientation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [p.x, p.y, p.z]
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--frames", type=int, default=120)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("output directory must be empty")
    args.output.mkdir(parents=True, exist_ok=True)
    for directory in ["rgb", "lidar", "truth"]:
        (args.output / directory).mkdir(exist_ok=True)
    scene_path = args.output / "scene.usda"
    scene, boxes = build_scene(scene_path)
    backend, renderer, raycaster = MujocoBackend(), MujocoRenderer(), MujocoRaycaster()
    revision = scene_revision(scene)
    camera = CameraConfig(
        "world/rig/camera", width=1920, height=1536, fx=1012.59, fy=1012.59, cx=960, cy=768
    )
    pattern_path = LfsPath("mid360_pattern/fourier.npz")
    scan = Mid360Scan(pattern_path, downsample=1)
    timing, poses = [], []
    try:
        backend.load(scene, 2_000_000, (0, 0, 0))
        print("bodies", backend.body_ids, "roots", backend.root_ids, flush=True)
        renderer.load(scene, (camera,))
        raycaster.load(scene)
        for i in range(args.frames * 2):
            started = time.perf_counter()
            t = i * 0.1
            phase = i / max(args.frames * 2 - 1, 1)
            x = -1 + 1.3 * np.sin(np.pi * phase) ** 2
            y = 0.4 * np.sin(2 * np.pi * phase)
            yaw = 0.17 * np.sin(2 * np.pi * phase)
            quat = Rotation.from_euler("z", yaw).as_quat()
            backend.place("world/rig", (x, y, 0, *quat))
            my = 0 if i < args.frames else 2.2
            backend.place("world/moving", (2.6, my, 0.35, 0, 0, 0, 1))
            bodies = backend.read_bodies()
            sample = WorldState(
                header=SampleHeader(
                    clock_id="geometry-eval",
                    epoch=1,
                    time_ns=int(t * 1e9),
                    source_id="sim2",
                    sequence=i,
                    frame_id="world",
                ),
                model_revision=revision,
                bodies_length=len(bodies),
                bodies=bodies,
                joint_truth=backend.read_joints(()),
                cbor_observations_length=0,
                cbor_observations=[],
            )
            by_id = {b.body_id: matrix(b.pose) for b in bodies}
            cam_pose, lidar_pose = by_id[camera.frame_id], by_id["world/rig/lidar"]
            rays, _offsets, _channels = scan.rays(int(t * 1e9), 100_000_000)
            world_dirs = rays @ lidar_pose[:3, :3].T
            origins = np.broadcast_to(lidar_pose[:3, 3], world_dirs.shape).copy()
            raycaster.set_poses(sample)
            ranges, _normals = raycaster.cast(origins, world_dirs)
            valid = (ranges > 0.05) & (ranges < 10)
            points = (rays[valid] * ranges[valid, None]).astype(np.float32)
            np.savez_compressed(
                args.output / "lidar" / f"{i:04d}.npz", points=points, pose=lidar_pose, time=t
            )
            if i % 2 == 0:
                rgb, depth = renderer.render(sample, (camera.frame_id,))[camera.frame_id]
                cv2.imwrite(
                    str(args.output / "rgb" / f"{i // 2:04d}.jpg"),
                    cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                    [cv2.IMWRITE_JPEG_QUALITY, 95],
                )
                np.savez_compressed(
                    args.output / "truth" / f"{i // 2:04d}.npz",
                    depth=depth,
                    pose=cam_pose,
                    base_pose=by_id["world/rig"],
                    time=t,
                    moving_center=[2.6, my, 0.35],
                )
                poses.append(cam_pose.tolist())
            timing.append(time.perf_counter() - started)
            if i % 20 == 0:
                print("acquisition", i, "points", len(points), "seconds", timing[-1], flush=True)
    finally:
        renderer.close()
        raycaster.close()
        backend.close()
    metadata = dict(
        frames=args.frames,
        camera_hz=5,
        lidar_hz=10,
        camera_K=[[camera.fx, 0, camera.cx], [0, camera.fy, camera.cy], [0, 0, 1]],
        camera_size=[camera.width, camera.height],
        camera_D=[0] * 8,
        camera_poses=poses,
        static_boxes=boxes,
        hole=[1.2, 2.1, -0.45, 0.45],
        dynamic_move_time=args.frames * 0.1,
        scene_revision=revision,
        lidar_pattern_sha256=hashlib.sha256(pattern_path.read_bytes()).hexdigest(),
        acquisition_seconds=timing,
        render_revision="v2 floor markings top at +2 mm; no coplanar floor surfaces",
        limitations=[
            "prescribed trajectory; no dynamics",
            "instantaneous scans; no motion distortion",
            "ideal pinhole RGB and ranges; no sensor noise",
            "synthetic primitives, no R1 body self-occlusion",
            "R1-like camera/lidar heights; not calibrated R1 articulated head",
        ],
    )
    (args.output / "metadata.json").write_text(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
