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


"""Check the Sim2 renderer and physics models from the actual G1 camera mounts."""

from contextlib import ExitStack

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim, wrist_path
from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
from dimos.sim2.camera import SimCamera
from dimos.sim2.description import compose_usds
from dimos.sim2.geometry.mujoco import build_scene


@pytest.mark.self_hosted
def test_wrist_optics_follow_cad_without_moving_the_housings() -> None:
    blueprint = unitree_g1_sonic_wbc.solidify(choices={"backend": "mujoco", "policy": "sonic"})
    with ExitStack() as resources:
        body = next(atom for atom in blueprint.blueprints if atom.module is G1Dex1BodySim)
        g1 = G1Dex1BodySim(**body.kwargs, rpc_transport=_MemoryRPC)
        resources.callback(g1.stop)
        parts: list[tuple[str, str | None]] = [(g1.local_usd(), None)]
        original = parts.copy()
        for atom in blueprint.blueprints:
            if atom.module is not SimCamera or "_wrist_camera/" not in atom.name:
                continue
            camera = SimCamera(**atom.kwargs, rpc_transport=_MemoryRPC)
            resources.callback(camera.stop)
            parts.append((camera.local_usd(), camera.attached_to()))
            # Compare to the previous unshifted SimCamera body in the same importer.
            baseline = SimCamera(
                instance_name=atom.name,
                attached_to=camera.config.attached_to,
                mass_kg=0.02,
                size_m=(0.025, 0.025, 0.02),
                rpc_transport=_MemoryRPC,
            )
            resources.callback(baseline.stop)
            original.append((baseline.local_usd(), baseline.attached_to()))

    world = compose_usds(parts)
    render = build_scene(world, kinematic=True).compile()
    data = mujoco.MjData(render)
    mujoco.mj_forward(render, data)
    for side in ("left", "right"):
        wrist = data.body(f"main/{wrist_path(side)}")
        optical = data.site(f"main/{side}_wrist_camera/camera_optical")
        local = wrist.xmat.reshape(3, 3).T
        np.testing.assert_allclose(
            local @ (optical.xpos - wrist.xpos), (0.090, 0, 0.061982), atol=1e-8
        )
        axes = local @ optical.xmat.reshape(3, 3)
        np.testing.assert_allclose(axes[:, 2], (0.81915204, 0, -0.57357644), atol=1e-8)
        np.testing.assert_allclose(axes[:, 0], (0, -1, 0), atol=1e-8)

    physics = build_scene(world).compile()
    previous = build_scene(compose_usds(original)).compile()
    for field in (
        "body_mass",
        "body_inertia",
        "body_ipos",
        "body_pos",
        "body_quat",
        "geom_pos",
        "geom_size",
        "geom_quat",
        "geom_contype",
        "geom_conaffinity",
    ):
        np.testing.assert_array_equal(
            getattr(physics, field), getattr(previous, field), err_msg=field
        )
