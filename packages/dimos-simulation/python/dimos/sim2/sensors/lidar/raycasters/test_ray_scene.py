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

import mujoco
import numpy as np
import pytest

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import (
    RayScene,
    RaySceneRaycaster,
    take_world_meshes,
)
from dimos.sim2.state import named_world_state

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


@pytest.fixture
def pushers(mujoco_usd) -> tuple[UsdModel, WorldState]:
    world = UsdModel.from_file(
        Path(dimos.sim2.description.__file__).parent / "fixtures" / "pushers.usda"
    )
    backend = MujocoBackend()
    backend.load(world, 2_000_000)
    try:
        bodies = backend.read_bodies()
        sample = named_world_state(
            WorldState(
                model_revision=scene_revision(world),
            ),
            list(backend.body_ids),
            bodies,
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
    seen = next(iter(caster.seen_bodies))
    with pytest.raises(ValueError, match="sees"):
        caster.cast(origins, rays, seen)
    unseen = next(body for body in caster.body_ids if body not in caster.seen_bodies)
    caster.cast(origins, rays, unseen)


def _box(lo: tuple[float, float, float], hi: tuple[float, float, float]) -> str:
    """A closed box mesh's USD attributes: 6 quads (12 triangles once imported)."""
    corners = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    quads = [0, 1, 3, 2, 4, 6, 7, 5, 0, 4, 5, 1, 2, 3, 7, 6, 0, 2, 6, 4, 1, 5, 7, 3]
    return (
        f"int[] faceVertexCounts = [{', '.join(['4'] * 6)}]\n"
        f"        int[] faceVertexIndices = {quads}\n"
        f"        point3f[] points = [{', '.join(str(corner) for corner in corners)}]"
    )


# A world of static meshes as a scene's are (one moved and scaled, one transparent, one a hidden collider) and a body's mesh.
_MESHES = f"""#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "world"
{{
    def Mesh "floor"
    {{
        {_box((-3, -3, -0.1), (3, 3, 0))}
    }}

    def Mesh "wall"
    {{
        {_box((0, -1, 0), (0.1, 1, 1))}
        float3 xformOp:scale = (1, 2, 1.5)
        float xformOp:rotateZ = 30
        double3 xformOp:translate = (2, 0.5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    }}

    def Mesh "glass"
    {{
        {_box((-1.1, -2, 0), (-1, 2, 2))}
        float[] primvars:displayOpacity = [0]
    }}

    def Mesh "hull" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        {_box((-2, 1, 0), (2, 1.1, 2))}
        int mjc:group = 3
    }}

    def Xform "crate" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {{
        double3 xformOp:translate = (0, -1.5, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]

        def Mesh "shell"
        {{
            {_box((0, 0, 0), (0.4, 0.4, 0.4))}
        }}
    }}
}}
"""


def test_static_meshes_taken_before_compiling_cast_as_mujoco_casts_them(mujoco_usd):
    world = UsdModel.from_layer(_MESHES)
    taken = take_world_meshes(build_optical_scene(world))
    # The floor's and the wall's triangles, never the transparent glass's or the hidden hull's.
    assert len(taken[1]) == 24
    sample = _resting(world)
    rng = np.random.default_rng(0)
    directions = rng.normal(size=(5000, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    origins = np.broadcast_to([0.2, 0.1, 0.6], directions.shape).copy()
    casts = []
    for caster in (RaySceneRaycaster(), MujocoRaycaster()):
        caster.load(world)
        caster.set_poses(sample)
        casts.append(caster.cast(origins, directions))
    (rust, rust_normals), (reference, reference_normals) = casts
    rust_hits, reference_hits = rust >= 0, reference >= 0
    assert reference_hits.sum() > 1000
    assert (rust_hits == reference_hits).mean() > 0.999
    both = rust_hits & reference_hits
    assert np.abs(rust[both] - reference[both]).max() < 1e-4
    assert (
        np.abs(np.abs(np.sum(rust_normals[both] * reference_normals[both], axis=1)) - 1).max()
        < 1e-4
    )


def test_a_scene_with_no_bodies_casts_after_posing(mujoco_usd):
    world = UsdModel.from_layer(_MESHES[: _MESHES.index('    def Xform "crate"')] + "}\n")
    caster = RaySceneRaycaster()
    caster.load(world)
    caster.set_poses(_resting(world))
    distance, _ = caster.cast(np.array([[0.2, 0.1, 0.6]]), np.array([[0.0, 0.0, -1.0]]))
    assert distance[0] == pytest.approx(0.6, abs=1e-4)


def _resting(world: UsdModel) -> WorldState:
    """The world's bodies where it authors them."""
    backend = MujocoBackend()
    backend.load(world, 2_000_000)
    try:
        bodies = backend.read_bodies()
        return named_world_state(
            WorldState(
                model_revision=scene_revision(world),
            ),
            list(backend.body_ids),
            bodies,
        )
    finally:
        backend.close()


def test_a_static_heightfield_is_triangulated_as_mujocos_own_ray_casts_it() -> None:
    xml = """
    <mujoco>
      <asset><hfield name="terrain" nrow="5" ncol="7" size="3 2 1.5 0.1"/></asset>
      <worldbody><geom name="ground" type="hfield" hfield="terrain" group="0"/></worldbody>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    rng = np.random.default_rng(1)
    hfield = model.geom_dataid[0]
    # A gentle rolling floor: within one grid cell the two triangles and MuJoCo's own patch
    # agree closely; a sharp, high-frequency terrain would not (each cell is flattened to 2 triangles).
    model.hfield_data[model.hfield_adr[hfield] : model.hfield_adr[hfield] + 35] = 0.5 + rng.uniform(
        -0.01, 0.01, 35
    )
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_forward(model, data)

    scene = RayScene(model, data, groups=(0,))
    scene.set_poses(np.zeros((0, 7)))
    rays = 400
    directions = np.column_stack(
        [
            rng.uniform(-2.9, 2.9, rays),
            rng.uniform(-1.9, 1.9, rays),
            np.full(rays, -5.0),
        ]
    )
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    origin = np.array([0.0, 0.0, 5.0])
    embree_dist, _ = scene.cast(origin, directions, 1e9)
    geomid = np.array([-1], dtype=np.int32)
    mujoco_dist = np.array(
        [mujoco.mj_ray(model, data, origin, d, None, 1, -1, geomid) for d in directions]
    )
    assert (embree_dist >= 0).all() and (mujoco_dist >= 0).all()
    # Within one grid cell (0.5-1 m here) a flat 2-triangle split tracks a 1 cm bump to about its own size.
    assert np.abs(embree_dist - mujoco_dist).max() < 2e-2
