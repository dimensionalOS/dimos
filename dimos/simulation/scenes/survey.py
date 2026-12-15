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


"""Author a reviewed proxy scene and check the actual Sim2 collision and sensor geometry."""

from __future__ import annotations

from dataclasses import asdict
import itertools
import json
from pathlib import Path
import tempfile
from typing import Any

import cv2
import mujoco
import numpy as np

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.perception.survey.landmarks import Point
from dimos.perception.survey.room import Room
from dimos.perception.survey.video import sha256
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import SimSceneConfig, scene_usd
from dimos.simulation.scenes.procedural import Box
from dimos.utils.usd_utils.pxr import load_pxr


def geometry(room: Room) -> dict[str, Box]:
    scale = room.survey.metres_per_unit
    patches = room.draft.patches
    plan = room.plan
    floor = patches["floor"]
    x, y, _ = np.asarray(floor.center) * scale
    result = {
        "floor": Box(
            (x, y, -0.025),
            (floor.span[0] * scale / 2, floor.span[1] * scale / 2, 0.025),
            "floor",
            floor.yaw,
        )
    }
    for key, entity in plan.entities.items():
        p = patches[key]
        x, y, top = np.asarray(p.center) * scale
        a, b = np.asarray(p.span) * scale / 2
        if entity.wall_thickness_m:
            if entity.support != "floor" or entity.mass_kg:
                raise ValueError(f"{key} must be a fixed wall")
            result[key] = Box((x, y, top), (a, entity.wall_thickness_m / 2, b), "wall", p.yaw)
            continue
        if entity.support != "floor":
            parent = plan.entities.get(entity.support)
            if not parent or parent.support != "floor" or parent.mass_kg or parent.wall_thickness_m:
                raise ValueError(f"{key} requires a fixed horizontal support")
        base = patches[entity.support].center[2] * scale if entity.support != "floor" else 0.0
        if top <= base + plan.uncertainty_m:
            raise ValueError(f"{key} height is unresolved")
        result[key] = Box((x, y, (base + top) / 2), (a, b, (top - base) / 2), "clutter", p.yaw)
    return result


def _basis(box: Box) -> Point:
    c, s = np.cos(box.yaw), np.sin(box.yaw)
    return np.array([[c, s], [-s, c]])


def _fit_margin(base: Box, obj: Box) -> float:
    """Smallest edge clearance on a horizontal support, accounting for relative yaw."""
    reach = np.abs(_basis(base) @ _basis(obj).T) @ obj.half[:2]
    return float(np.min(base.half[:2] - reach - np.abs(base.local(np.array(obj.center[:2])))))


def _separation(a: Box, b: Box) -> float:
    axes = np.vstack((_basis(a), _basis(b)))
    delta = np.abs(axes @ (np.array(a.center[:2]) - b.center[:2]))
    return float(
        np.max(
            delta
            - np.abs(axes @ _basis(a).T) @ a.half[:2]
            - np.abs(axes @ _basis(b).T) @ b.half[:2]
        )
    )


def clearances(room: Room, boxes: dict[str, Box]) -> dict[str, float]:
    """Conservative separating-axis checks over whole segments, including turns."""
    plan = room.plan
    route = np.asarray(plan.approach_xy_m)
    radius = float(np.linalg.norm(plan.envelope_m[:2]) / 2)
    floor = boxes["floor"]
    margins = {"floor": float(np.min(floor.half[:2] - np.abs(floor.local(route)))) - radius}
    for name, e in plan.entities.items():
        box = boxes[name]
        if box.kind != "wall":
            margins[f"support/{name}"] = _fit_margin(boxes[e.support], box)
        for other, j in plan.entities.items():
            if (
                name < other
                and e.support == j.support
                and (box.kind != "wall" or boxes[other].kind != "wall")
            ):
                margins[f"gap/{name}/{other}"] = _separation(box, boxes[other])
        # Include every obstacle vertically overlapping the body's swept envelope.
        if box.center[2] - box.half[2] > plan.envelope_m[2] + plan.uncertainty_m:
            continue
        for i, (start, end) in enumerate(itertools.pairwise(route)):
            delta = end - start
            length = float(np.linalg.norm(delta))
            if length < 1e-6:
                raise ValueError("Repeated approach waypoint")
            mid = (start + end) / 2
            line = Box(
                (mid[0], mid[1], 0),
                (length / 2, 0.0, 0.0),
                "clutter",
                float(np.arctan2(delta[1], delta[0])),
            )
            margins[f"approach/{i}/{name}"] = _separation(box, line) - radius
    roles = plan.roles
    target, item = boxes[roles.destination], boxes[roles.item]
    landing = Box(target.center, item.half, "clutter", item.yaw)
    margins["landing"] = _fit_margin(target, landing)
    for name, e in plan.entities.items():
        if e.support == roles.destination:
            margins[f"landing/{name}"] = _separation(boxes[name], landing)
    # Opposite deviations of two boundaries can consume twice the assumed error.
    failed = {k: round(v, 5) for k, v in margins.items() if v <= 2 * plan.uncertainty_m}
    if failed:
        raise ValueError(f"Blocked or uncertain support, landing or approach (metres): {failed}")
    return margins


def occupancy(room: Room, boxes: dict[str, Box]) -> OccupancyGrid:
    """Scene-aligned static map. Only the reviewed swept strip is marked free."""
    floor = boxes["floor"]
    low = np.asarray(floor.center[:2]) - floor.reach()[:2]
    resolution = max(0.025, 2 * max(floor.reach()) / 1024)
    w, h = np.ceil(np.array(floor.reach()[:2]) * 2 / resolution).astype(int)
    y, x = np.indices((h, w))
    xy = low + (np.column_stack((x.ravel(), y.ravel())) + 0.5) * resolution
    grid = np.full(len(xy), -1, dtype=np.int8)
    route = np.array(room.plan.approach_xy_m)
    for start, end in itertools.pairwise(route):
        delta = end - start
        t = np.clip(((xy - start) @ delta) / (delta @ delta), 0, 1)
        grid[
            np.linalg.norm(xy - start - t[:, None] * delta, axis=1)
            < min(room.plan.envelope_m[:2]) / 2
        ] = 0
    for name, entity in room.plan.entities.items():
        if not entity.mass_kg:
            grid[boxes[name].gap(xy) <= resolution / np.sqrt(2)] = 100
    return OccupancyGrid(
        grid=grid.reshape(h, w),
        resolution=resolution,
        origin=Pose(float(low[0]), float(low[1]), 0),
        frame_id="world",
        ts=0.0,
    )


def _layer(room: Room, boxes: dict[str, Box]) -> str:
    pxr = load_pxr()
    geom = pxr.UsdGeom
    physics = pxr.UsdPhysics
    stage = pxr.Usd.Stage.CreateInMemory()
    geom.SetStageMetersPerUnit(stage, 1.0)
    geom.SetStageUpAxis(stage, geom.Tokens.z)
    stage.SetDefaultPrim(geom.Xform.Define(stage, "/world").GetPrim())
    for name, box in boxes.items():
        path = f"/world/{name}"
        body = geom.Xform.Define(stage, path)
        body.AddTranslateOp().Set(pxr.Gf.Vec3d(*box.center))
        body.AddRotateZOp().Set(float(np.degrees(box.yaw)))
        entity = room.plan.entities.get(name)
        moving = entity.mass_kg if entity else None
        if moving:
            physics.RigidBodyAPI.Apply(body.GetPrim())
            # The native reader computes density-based mass unless the whole
            # inertial frame is present. Use the reviewed solid box assumption.
            mass = physics.MassAPI.Apply(body.GetPrim())
            mass.CreateMassAttr(moving)
            mass.CreateCenterOfMassAttr(pxr.Gf.Vec3f(0, 0, 0))
            mass.CreatePrincipalAxesAttr(pxr.Gf.Quatf(1, 0, 0, 0))
            squared = np.square(box.half)
            mass.CreateDiagonalInertiaAttr(pxr.Gf.Vec3f(*((squared.sum() - squared) * moving / 3)))
        cube = geom.Cube.Define(stage, path + "/shape")
        cube.CreateSizeAttr(1.0)
        cube.AddScaleOp().Set(pxr.Gf.Vec3f(*(2 * np.array(box.half))))
        cube.CreateDisplayColorAttr(
            [pxr.Gf.Vec3f(*((0.85, 0.38, 0.09) if moving else (0.5, 0.58, 0.61)))]
        )
        physics.CollisionAPI.Apply(cube.GetPrim())
    spawn = geom.Xform.Define(stage, "/world/spawn")
    spawn.GetPrim().AddAppliedSchema("DimosSpawnAPI")
    spawn.AddTranslateOp().Set(pxr.Gf.Vec3d(*room.plan.approach_xy_m[0], 0.0))
    guide = geom.Cube.Define(stage, "/world/spawn/volume")
    guide.CreatePurposeAttr(geom.Tokens.guide)
    guide.CreateSizeAttr(1.0)
    guide.AddTranslateOp().Set(pxr.Gf.Vec3d(0.0, 0.0, room.plan.envelope_m[2] / 2))
    guide.AddScaleOp().Set(pxr.Gf.Vec3f(*room.plan.envelope_m))
    return str(stage.GetRootLayer().ExportToString())


def _check_geometry(
    model: mujoco.MjModel, data: mujoco.MjData, boxes: dict[str, Box]
) -> dict[str, int]:
    mujoco.mj_forward(model, data)
    result = {}
    if model.ngeom != len(boxes):
        raise ValueError(f"Expected {len(boxes)} shapes, compiled {model.ngeom}")
    for name, box in boxes.items():
        geom = model.geom(f"/world/{name}/shape")
        if not (
            geom.type[0] == mujoco.mjtGeom.mjGEOM_BOX
            and np.allclose(geom.size, box.half, atol=1e-6)
            and np.allclose(data.geom_xpos[geom.id], box.center, atol=1e-6)
            and np.allclose(data.geom_xmat[geom.id].reshape(3, 3)[:2, :2], _basis(box).T, atol=1e-6)
        ):
            raise ValueError(f"Compiled geometry differs from the review for {name}")
        result[name] = geom.id
    return result


def _views(
    model: mujoco.MjModel, data: mujoco.MjData, room: Room, ids: dict[str, int], output: Path
) -> dict[str, dict[str, int]]:
    """Cast through the recovered optical model. Missing rays stay black."""
    axes = np.asarray(room.draft.axes)
    colors = np.zeros((model.ngeom + 1, 3), dtype=np.uint8)
    for name, i in ids.items():
        colors[i] = (84, 103, 114) if name == "floor" else (160, 173, 187)
    roles = room.plan.roles
    colors[ids[roles.source]] = (161, 152, 42)
    colors[ids[roles.destination]] = (227, 144, 63)
    colors[ids[roles.item]] = (49, 143, 249)
    counts = {}
    for image, view in room.check_cameras.items():
        f, cx, cy, k = view.intrinsics
        factor = min(1.0, 800 / max(view.width, view.height))
        w, h = round(view.width * factor), round(view.height * factor)
        y, x = np.indices((h, w))
        xy = np.column_stack(
            ((x.ravel() + 0.5) * view.width / w, (y.ravel() + 0.5) * view.height / h)
        )
        camera = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])
        slopes = cv2.undistortPoints(xy[:, None, :], camera, np.array([k, 0.0, 0.0, 0.0])).reshape(
            -1, 2
        )
        rays = (
            np.column_stack((slopes, np.ones(len(xy)))) @ np.array(view.camera_from_world) @ axes.T
        )
        rays /= np.linalg.norm(rays, axis=1, keepdims=True)
        origin = axes @ (np.array(view.center) - room.draft.origin) * room.survey.metres_per_unit
        geom = np.full(len(xy), -1, dtype=np.int32)
        normal = np.zeros_like(rays)
        mujoco.mj_multiRay(
            model,
            data,
            origin,
            np.ascontiguousarray(rays).ravel(),
            None,
            True,
            -1,
            geom,
            np.empty(len(xy)),
            normal.ravel(),
            len(xy),
            1e6,
        )
        counts[image] = {name: int(np.sum(geom == idx)) for name, idx in ids.items()}
        light = np.clip(0.68 + normal @ np.array([0.12, -0.18, 0.32]), 0.25, 1)
        rendered = (colors[geom] * light[:, None]).reshape(h, w, 3).astype(np.uint8)
        overlay = cv2.imread(str(output / "checks" / image))
        if overlay is None or not cv2.imwrite(
            str(output / image), np.hstack((cv2.resize(overlay, (w, h)), rendered))
        ):
            raise OSError("Could not save simulation comparison")
    for role in (roles.source, roles.destination, roles.item):
        if not any(frame[role] for frame in counts.values()):
            raise ValueError(f"{role} is hidden in every rendered check view")
    return counts


def _landing(
    model: mujoco.MjModel, room: Room, boxes: dict[str, Box], ids: dict[str, int]
) -> float:
    """Drop the body over the destination centre and shifted corners, independently of any policy."""
    item = room.plan.roles.item
    target = room.plan.roles.destination
    body = model.body(int(model.geom_bodyid[ids[item]]))
    joint = model.joint(int(body.jntadr[0]))
    if joint.type[0] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError("Expected a free item")
    idx = int(joint.qposadr[0])
    goal = boxes[target]
    z = goal.center[2] + goal.half[2] + boxes[item].half[2]
    worst = 0.0
    for x, y in ((0, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)):
        data = mujoco.MjData(model)
        xy = np.asarray(goal.center[:2]) + np.array([x, y]) * room.plan.uncertainty_m
        data.qpos[idx : idx + 3] = [*xy, z + 0.01]
        mujoco.mj_step(model, data, nstep=round(1 / model.opt.timestep))
        mujoco.mj_forward(model, data)
        error = float(np.linalg.norm(data.geom_xpos[ids[item]] - [*xy, z]))
        if not (
            error < 0.005 and any(set(c.geom) == {ids[item], ids[target]} for c in data.contact)
        ):
            raise ValueError(f"Unstable landing on {target} near {xy}")
        worst = max(worst, error)
    return worst


def inspect(
    path: Path, room: Room, boxes: dict[str, Box], *, render_to: Path | None = None
) -> dict[str, Any]:
    usd = scene_usd(path)
    SimSceneConfig(usd=usd)
    sensor = build_scene(usd, kinematic=True).compile()
    observed = mujoco.MjData(sensor)
    sensor_ids = _check_geometry(sensor, observed, boxes)
    checks: dict[str, Any] = {}
    if render_to is not None:
        checks["visible_pixels"] = _views(sensor, observed, room, sensor_ids, render_to)
    model = compile_world(path).compile()
    data = mujoco.MjData(model)
    ids = _check_geometry(model, data, boxes)
    if not np.all(model.geom_contype):
        raise ValueError("A collider was disabled during import")
    mujoco.mj_step(model, data, nstep=round(1 / model.opt.timestep))
    mujoco.mj_forward(model, data)
    drift = {}
    for name, e in room.plan.entities.items():
        if not e.mass_kg:
            continue
        body = model.body(int(model.geom_bodyid[ids[name]]))
        if body.dofnum[0] != 6 or not np.isclose(body.mass[0], e.mass_kg):
            raise ValueError(f"Incorrect mass or mobility for {name}")
        drift[name] = float(np.linalg.norm(data.geom_xpos[ids[name]] - boxes[name].center))
        pair = {ids[name], ids[e.support]}
        if not (drift[name] < 0.005 and any(set(c.geom) == pair for c in data.contact)):
            raise ValueError(f"{name} did not settle on {e.support}")
    checks["settling_drift_m"] = drift
    checks["worst_landing_error_m"] = _landing(model, room, boxes, ids)
    return checks


def export_room(room: Room, output: Path) -> dict[str, Any]:
    if Room.model_validate_json((output / "room.json").read_bytes()) != room:
        raise ValueError("Changed room since review")
    boxes = geometry(room)
    margins = clearances(room, boxes)
    if any((output / key).exists() for key in ("scene.usda", "report.json", "occupancy.lcm")):
        raise FileExistsError("Keep the earlier scene intact. Export a separate revision")
    with tempfile.TemporaryDirectory(dir=output) as temp:
        usd = Path(temp) / "scene.usda"
        usd.write_text(_layer(room, boxes))
        evidence = inspect(usd, room, boxes, render_to=output)
        usd.rename(output / "scene.usda")
    (output / "occupancy.lcm").write_bytes(occupancy(room, boxes).lcm_encode())
    report = {
        "sha256": {
            file: sha256(output / file) for file in ("room.json", "scene.usda", "occupancy.lcm")
        },
        "frame": "world",
        "static_map": "reviewed approach only",
        "clearance_m": margins,
        "max_boundary_shift_m": room.plan.uncertainty_m,
        **evidence,
        "boxes": {name: asdict(box) for name, box in boxes.items()},
    }
    (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report
