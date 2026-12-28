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

from pathlib import Path

import numpy as np
import pytest

from dimos.m20_sim2.sensors.ray_scene import RaySceneRaycaster
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


@pytest.fixture
def pushers() -> tuple[UsdModel, WorldState]:
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    world = UsdModel.from_file(
        Path(dimos.sim2.description.__file__).parent / "fixtures" / "pushers.usda"
    )
    backend = MujocoBackend()
    backend.load(world, 2_000_000)
    try:
        bodies = backend.read_bodies()
        sample = WorldState(
            header=SampleHeader(clock_id="test", source_id="sim/observations", frame_id="world"),
            model_revision=scene_revision(world),
            body_ids_length=len(bodies),
            body_ids=list(backend.body_ids),
            body_values_length=bodies.size,
            body_values=bodies.ravel().tolist(),
            joint_truth=backend.read_joints(backend.joint_ids),
        )
    finally:
        backend.close()
    return world, sample


def test_rust_rays_hit_what_mujocos_rays_hit(pushers):
    world, sample = pushers
    rng = np.random.default_rng(0)
    directions = rng.normal(size=(5000, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    origins = np.broadcast_to([0.0, 0.0, 0.5], directions.shape).copy()
    casts = []
    for caster in (RaySceneRaycaster(), MujocoRaycaster()):
        caster.load(world)
        caster.set_poses(sample)
        casts.append(caster.cast(origins, directions)[0])
    rust, reference = casts
    rust_hits, reference_hits = rust >= 0, reference >= 0
    assert reference_hits.sum() > 1000
    assert (rust_hits == reference_hits).mean() > 0.999
    both = rust_hits & reference_hits
    # Embree takes the triangles as float32.
    assert np.abs(rust[both] - reference[both]).max() < 1e-4


def test_a_cast_leaves_out_only_bodies_the_scene_does_not_see(pushers):
    world, sample = pushers
    caster = RaySceneRaycaster()
    caster.load(world)
    caster.set_poses(sample)
    rays = np.array([[0.0, 0.0, -1.0]])
    origins = np.array([[0.0, 0.0, 0.5]])
    seen = next(iter(caster._seen_bodies))
    with pytest.raises(ValueError, match="sees"):
        caster.cast(origins, rays, caster.geometry.model.body(seen).name)
    unseen = next(b for b in range(caster.geometry.model.nbody) if b not in caster._seen_bodies)
    caster.cast(origins, rays, caster.geometry.model.body(unseen).name)
