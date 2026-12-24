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

import mujoco
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT

pytest.importorskip("mujoco._usd", reason="this MuJoCo cannot read a USD")

_REPO = DIMOS_PROJECT_ROOT
# Every M20 hardware USD a sim twin puts in a world: one MuJoCo refuses (a massless moving link) fails the whole world's build.
M20_USD = "packages/dimos-m20/python/dimos/m20/assets/m20.usda"
# The M20's meshes are in Git LFS, which the regular runner does not fetch.
needs_m20_meshes = pytest.mark.self_hosted
HARDWARE_USDS = [
    pytest.param(M20_USD, marks=needs_m20_meshes),
    "packages/dimos-m20/python/dimos/m20/modules/airy/assets/airy.usda",
    "packages/dimos-m20/python/dimos/m20/modules/yesense/assets/yesense.usda",
    "packages/dimos-m20/python/dimos/m20/modules/rockchip_h264/assets/rockchip_h264_camera.usda",
]


@pytest.mark.parametrize("usd", HARDWARE_USDS)
def test_a_hardware_usd_compiles_in_mujoco(usd: str) -> None:
    mujoco.MjSpec.from_file(str(_REPO / usd)).compile()


@pytest.mark.parametrize("usd", HARDWARE_USDS)
def test_a_hardware_usd_is_one_body_its_mount_holds(usd: str) -> None:
    # A second rigid body under no joint would fall free of the mount, as a root of its own.
    spec = mujoco.MjSpec.from_file(str(_REPO / usd))
    roots = [body.name for body in spec.worldbody.bodies]
    assert len(roots) == 1, f"{usd} has the root bodies {roots}"


def test_no_m20_mount_is_a_mujoco_site() -> None:
    # A body mounted under a site prim is dropped, so each mount is a plain frame.
    from dimos.m20.utils.usd import M20_MOUNTS, M20_USD_PATH
    from dimos.utils.usd_utils.pxr import load_pxr

    stage = load_pxr().Usd.Stage.Open(str(M20_USD_PATH))
    for name, frame in M20_MOUNTS.roles().items():
        prim = stage.GetPrimAtPath(f"/{frame}")
        assert prim.IsValid(), name
        assert "MjcSiteAPI" not in prim.GetAppliedSchemas(), f"the {name} mount is a MuJoCo site"


def test_the_airy_s_frame_carries_no_geometry() -> None:
    # A sim lidar is blind to the geometry-less bodies up to the link it rides; a housing on its frame leaves it inside that link, every ray blocked.
    model = mujoco.MjSpec.from_file(
        str(_REPO / "packages/dimos-m20/python/dimos/m20/modules/airy/assets/airy.usda")
    ).compile()
    (frame,) = [b for b in range(model.nbody) if model.body(b).name.endswith("/lidar_link")]
    assert model.body_geomnum[frame] == 0


@needs_m20_meshes
def test_the_m20_collides_only_with_its_collision_shapes() -> None:
    # Its visual meshes colliding too (faceted wheels on the floor) turned it in place at zero command.
    model = mujoco.MjSpec.from_file(str(_REPO / M20_USD)).compile()
    colliding_meshes = [
        model.geom(g).name
        for g in range(model.ngeom)
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
        and (model.geom_contype[g] or model.geom_conaffinity[g])
    ]
    assert colliding_meshes == []
