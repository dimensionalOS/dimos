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

"""A ray scene's geoms as JSON, for the sim2_lidar NativeModule, which has no USD or MuJoCo of its own and casts the same triangles, planes and rounded geoms through dimos-sim2-ray-scene directly."""

import json
from pathlib import Path
import time

import mujoco
import numpy as np

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.sensors.lidar.raycasters.ray_scene import _matrices, scene_geoms, take_world_meshes
from dimos.simulation.sim_world.body import SCENE_VISUAL_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def scene_cache_path(scene: UsdModel, excluded_bodies: tuple[str, ...], cast_group: int) -> Path:
    """Where export_scene_cache writes this (scene, excluded_bodies, cast_group)'s geoms."""
    from dimos.utils.data import get_generated_data_dir  # local: avoids a cycle at import time

    key = "-".join([str(scene_revision(scene)), *sorted(excluded_bodies), str(cast_group)])
    return get_generated_data_dir(f"sim2/lidar_scene_cache/{key}.json")


def export_scene_cache(
    scene: UsdModel,
    excluded_bodies: tuple[str, ...] = (),
    *,
    cast_group: int = SCENE_VISUAL_GROUP,
    output: Path | None = None,
) -> Path:
    """Write this scene's cast geoms as JSON (the sim2_lidar NativeModule's scene_cache config field); the same cast_group and exclusions as RaySceneRaycaster.load, so the native cast matches it exactly. A keyed path (``output`` unset) that already exists is reused rather than rebuilt, as the .mjb model cache does."""
    path = output or scene_cache_path(scene, excluded_bodies, cast_group)
    if output is None and path.exists():
        logger.info("scene cache hit", path=str(path))
        return path
    started = time.perf_counter()
    spec = build_optical_scene(scene, cast_group=cast_group)
    world_triangles = take_world_meshes(spec, cast_group)
    geometry = MujocoGeometry(spec.compile(), scene_revision(scene))
    geometry.select_surfaces(excluded_bodies)
    model, data = geometry.model, geometry.data
    # The static triangles are taken where the data puts them: the scene's bodies at their authored poses.
    mujoco.mj_kinematics(model, data)
    blind = {model.body(name).id for name in excluded_bodies}
    geoms = scene_geoms(
        model, data, groups=(cast_group,), blind_to=blind, world_triangles=world_triangles
    )

    def body_name(mujoco_body_id: int) -> str:
        return str(geometry.body_ids[mujoco_body_id - 1])

    bodies = [
        {
            "body_path": body_name(body),
            "vertices": vertices.astype(np.float32).tolist(),
            "faces": faces.astype(np.uint32).tolist(),
            "radius": float(np.linalg.norm(vertices, axis=1).max()) if len(vertices) else 0.0,
        }
        for body, (vertices, faces) in zip(geoms.bodies, geoms.body_meshes, strict=True)
    ]

    shapes = np.concatenate([geoms.planes, geoms.rounded]).astype(np.int64)
    shape_bodies = model.geom_bodyid[shapes]
    # 0 (the world body's id) marks a shape that never moves, as no real body is id 0.
    moving_body = np.where(model.body_weldid[shape_bodies] != 0, shape_bodies, 0)
    # A moving shape's offset is body-local (geom_pos/geom_quat); a static one's is the world pose mj_kinematics put it at.
    local_pos = model.geom_pos[shapes]
    local_mat = _matrices(model.geom_quat[shapes][:, [1, 2, 3, 0]])
    world_pos = data.geom_xpos[shapes]
    world_mat = data.geom_xmat[shapes].reshape(-1, 3, 3)

    def shape_entry(row: int, geom: int) -> dict:
        moving = bool(moving_body[row])
        pos = local_pos[row] if moving else world_pos[row]
        mat = local_mat[row] if moving else world_mat[row]
        return {
            "body_path": body_name(int(moving_body[row])) if moving else None,
            "local_pos": pos.tolist(),
            "local_mat": mat.reshape(-1).tolist(),
        }

    planes = [
        {**shape_entry(row, geom), "half_size": model.geom_size[geom].tolist()}
        for row, geom in enumerate(geoms.planes)
    ]
    rounded = [
        {
            **shape_entry(len(geoms.planes) + row, geom),
            "kind": int(model.geom_type[geom]),
            "size": model.geom_size[geom].tolist(),
            "radius": float(model.geom_rbound[geom]),
        }
        for row, geom in enumerate(geoms.rounded)
    ]

    cache = {
        "scene_revision": geometry.revision,
        "excluded_bodies": list(excluded_bodies),
        "fixed_vertices": geoms.fixed_vertices.astype(np.float32).tolist(),
        "fixed_faces": geoms.fixed_faces.astype(np.uint32).tolist(),
        "bodies": bodies,
        "planes": planes,
        "rounded": rounded,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cache))
    logger.info(
        "scene cache built", path=str(path), seconds=round(time.perf_counter() - started, 2)
    )
    return path
