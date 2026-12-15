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


"""Rehearse a saved-map survey without access to the trial, object or starting pose."""

from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.utils import map_cloud_stream
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.lio import simulated_lidar_imu_mount
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.livox import LivoxSimConfig
from dimos.sim2.mujoco.ray_scene import RayScene
from dimos.simulation.scenes.kitchen_living.room import KitchenLivingConfig
from dimos.simulation.scenes.procedural import Box
from dimos.simulation.sensors.mid360.lidar import sim_mid360
from dimos.simulation.sensors.mid360.pattern import POINT_RATE
from dimos.simulation.sim_world.premap import base_poses
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def apartment_premap(
    survey: Path,
    output: Path,
    *,
    static_boxes: tuple[Box, ...] | None = None,
    route_m: tuple[tuple[float, float, float], ...] | None = None,
) -> None:
    """Save independent Mid-360 sweeps of the empty surveyed apartment in its table frame.

    This is an evaluation fixture. On hardware use the navigation stack's
    saved recording, registered to the work surfaces, directly.
    """
    if output.suffix != ".db" or output.exists():
        raise ValueError("Choose a new .db path for the simulated survey")
    if static_boxes is not None and (route_m is None or len(route_m) < 2):
        raise ValueError("Provide a reviewed survey route for a measured worksite")
    usd = KitchenLivingConfig(
        main_spawn="tote_approach",
        table_fixture=survey,
        retain_room=static_boxes is None,
        static_boxes=static_boxes or (),
    ).usd
    pxr = load_pxr()
    layer = layer_from(pxr, usd.usd, "survey", usd.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    stage.GetPrimAtPath("/apartment/tote_sand").SetActive(False)
    empty = UsdModel.from_layer(layer.ExportToString(), source_path=usd.source_path)
    model = build_scene(empty, kinematic=True).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    lidar = sim_mid360(RayScene(model, data, LivoxSimConfig().geom_groups), seed=81)
    # Survey the open aisle from both directions. The G1 Mid-360 looks
    # downwards. An upright survey mostly sees the ceiling, unlike live scans.
    route = np.array(
        [
            (1.6, 1.6, 0.0),
            (0.85, 0.0, 0.0),
            (1.0, -2.0, 0.0),
            (-2.0, -2.0, 0.0),
            (-3.0, 1.0, 0.0),
            (-1.0, 1.4, 0.0),
            (0.6, 1.0, 0.0),
            (2.8, -1.0, 0.0),
        ]
    )
    if route_m is not None:
        route = np.asarray(route_m, dtype=np.float64)
    mount = Rotation.from_quat(tuple(simulated_lidar_imu_mount().orientation)).as_matrix()
    hits = []
    for position, heading in base_poses(route, base_height=1.30, step=0.5):
        axes = heading @ mount
        scan = lidar.cast(position, axes, int(POINT_RATE // 5))
        hits.append((scan @ axes.T + position).astype(np.float32))
    cloud = PointCloud2.from_numpy(
        np.concatenate(hits), frame_id="map", timestamp=1.0
    ).voxel_downsample(0.021)
    output.parent.mkdir(exist_ok=True, parents=True)
    with SqliteStore(path=output) as db:
        db.stream(map_cloud_stream("survey", slashed=False), PointCloud2).append(cloud, ts=1.0)
