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


"""Build a public, entirely procedural station for the G1 packing practice suite.

Creates an editable metric USD, a simulated empty-room lidar survey and a tiny
development / reserve plan in a new directory. No robot, camera or room data.
See docs/usage/g1-packing.md for the installed practice and replay workflow.
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.evals.environments.g1_packing import PackingConfig
from dimos.evals.environments.lib.g1_plant import surveyed_plant
from dimos.evals.environments.lib.packing_score import PackingBodies
from dimos.evals.suites.g1_packing import load_cases
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.robot.unitree.g1.packing import PackingSite
from dimos.sim2.description import scene_revision
from dimos.sim2.mujoco.ray_scene import RayScene
from dimos.sim2.scene import SimSceneConfig, scene_usd
from dimos.simulation.scenes.surveyed_room import reviewed_usd
from dimos.simulation.sensors.mid360.lidar import sim_mid360
from dimos.simulation.sensors.mid360.pattern import POINT_RATE
from dimos.utils.usd_utils.pxr import load_pxr

Vec = tuple[float, float, float]
_SOURCE = WorkSurface("Bench", (-0.94, -0.30), (-0.58, 0.65), 0.75, ("+x",))
_GOAL = WorkSurface("Counter", (1.23, 1.93), (-0.58, 0.65), 0.79, ("-x",))
_BIN = (-0.455, 0.0)
_PICKUP = (-0.400, -0.25)
_CONTENTS = ((-0.060, 0.048), (-0.030, -0.014), (0.0, 0.048), (0.030, -0.014), (0.060, 0.048))
_BODIES = PackingBodies(
    tote="/world/crate",
    bottom="/world/crate/bottom",
    loose="/world/pump",
    packed=tuple(f"/world/stock{i}" for i in range(5)),
    source="/world/bench/top",
    destination="/world/counter/top",
    floor="/world/floor",
)


def _station(path: Path) -> None:
    usd = load_pxr()
    stage = usd.Usd.Stage.CreateInMemory()
    geom, physics, gf = usd.UsdGeom, usd.UsdPhysics, usd.Gf
    geom.SetStageMetersPerUnit(stage, 1.0)
    geom.SetStageUpAxis(stage, geom.Tokens.z)
    stage.SetDefaultPrim(geom.Xform.Define(stage, "/world").GetPrim())
    blue = (0.03, 0.22, 0.75)
    white = (0.90, 0.92, 0.95)

    def box(name: str, center: Vec, size: Vec, color: Vec = (0.54, 0.59, 0.65)) -> None:
        prim = geom.Cube.Define(stage, name)
        prim.CreateSizeAttr(1.0)
        prim.AddTranslateOp().Set(gf.Vec3d(*center))
        prim.AddScaleOp().Set(gf.Vec3f(*size))
        prim.CreateDisplayColorAttr([gf.Vec3f(*color)])
        physics.CollisionAPI.Apply(prim.GetPrim())

    def movable(
        name: str, origin: Vec, yaw: float, mass: float, com_z: float, inertia: Vec
    ) -> None:
        body = geom.Xform.Define(stage, name)
        body.AddTranslateOp().Set(gf.Vec3d(*origin))
        body.AddRotateZOp().Set(yaw)
        physics.RigidBodyAPI.Apply(body.GetPrim())
        props = physics.MassAPI.Apply(body.GetPrim())
        props.CreateMassAttr(mass)
        props.CreateCenterOfMassAttr(gf.Vec3f(0, 0, com_z))
        props.CreatePrincipalAxesAttr(gf.Quatf(1, 0, 0, 0))
        props.CreateDiagonalInertiaAttr(gf.Vec3f(*inertia))

    # Off-axis furniture gives geometric observability to a scan in the aisle.
    box(_BODIES.floor, (0.5, 0, -0.05), (7, 6, 0.1), (0.26, 0.32, 0.38))
    box("/world/west", (-3, 0, 1.5), (0.1, 6, 3))
    box("/world/east", (4, 0, 1.5), (0.1, 6, 3))
    box("/world/north", (0.5, 3, 1.5), (7, 0.1, 3))
    box("/world/south", (0.5, -3, 1.5), (7, 0.1, 3))
    box("/world/cabinet", (-1.6, 2.4, 0.95), (0.8, 0.9, 1.9))
    box("/world/post", (2.75, -1.8, 1.5), (0.35, 0.34, 3))
    box("/world/shelf", (-2.6, -0.85, 0.78), (0.55, 1.9, 1.56))
    box("/world/rack", (1.75, 2.1, 1.1), (1.35, 0.72, 2.2))
    for name, surface in (("bench", _SOURCE), ("counter", _GOAL)):
        x0, x1 = surface.x
        y0, y1 = surface.y
        height = surface.height - 0.04
        geom.Xform.Define(stage, "/world/" + name)
        box(
            f"/world/{name}/top",
            ((x0 + x1) / 2, (y0 + y1) / 2, height + 0.02),
            (x1 - x0, y1 - y0, 0.04),
            (0.78, 0.65, 0.46),
        )
        for i, x in enumerate((x0 + 0.055, x1 - 0.055)):
            for j, y in enumerate((y0 + 0.055, y1 - 0.055)):
                box(f"/world/{name}/leg{i}{j}", (x, y, height / 2), (0.05, 0.05, height))

    # Thin wall tote and square pump bottles. Roots are at the bottom centre.
    # Inertial properties approximate moulded plastic and partially filled bottles.
    bin_path = _BODIES.tote
    movable(
        bin_path, (*_BIN, _SOURCE.height + 0.0006), 90.0, 0.28, 0.041, (0.00112, 0.00222, 0.00282)
    )
    box(_BODIES.bottom, (0, 0, 0.0035), (0.287, 0.190, 0.007), blue)
    for label, sign in (("a", -1), ("b", 1)):
        box(f"{bin_path}/side{label}", (0, sign * 0.094, 0.056), (0.29, 0.005, 0.098), blue)
        box(f"{bin_path}/end{label}", (sign * 0.1425, 0, 0.056), (0.005, 0.183, 0.098), blue)
        box(f"{bin_path}/edge{label}", (0, sign * 0.0955, 0.103), (0.299, 0.009, 0.006), blue)
        box(f"{bin_path}/lip{label}", (sign * 0.144, 0, 0.103), (0.009, 0.182, 0.006), blue)
    bottles = [(_BODIES.loose, (*_PICKUP, _SOURCE.height + 0.001))]
    bottles.extend(
        (name, (_BIN[0] + x, _BIN[1] + y, _SOURCE.height + 0.008))
        for name, (x, y) in zip(_BODIES.packed, _CONTENTS, strict=True)
    )
    for name, position in bottles:
        movable(name, position, 0.0, 0.24, 0.065, (0.00063, 0.00063, 0.00010))
        color = (0.85, 0.17, 0.08) if name == _BODIES.loose else (0.12, 0.54, 0.42)
        box(name + "/vessel", (0, 0, 0.063), (0.05, 0.05, 0.126), color)
        for part, z, r, h in (("cap", 0.132, 0.017, 0.012), ("neck", 0.1505, 0.0105, 0.025)):
            shape = geom.Cylinder.Define(stage, f"{name}/{part}")
            shape.AddTranslateOp().Set(gf.Vec3d(0, 0, z))
            shape.CreateRadiusAttr(r)
            shape.CreateHeightAttr(h)
            shape.CreateDisplayColorAttr([gf.Vec3f(*white)])
            physics.CollisionAPI.Apply(shape.GetPrim())
        box(name + "/button", (0.008, 0, 0.167), (0.044, 0.018, 0.008), white)
    spawn = geom.Xform.Define(stage, "/world/spawn")
    spawn.GetPrim().AddAppliedSchema("DimosSpawnAPI")
    spawn.AddTranslateOp().Set(gf.Vec3d(0, 0, 0))
    guide = geom.Cube.Define(stage, "/world/spawn/volume")
    guide.CreatePurposeAttr(geom.Tokens.guide)
    guide.CreateSizeAttr(1.0)
    guide.AddTranslateOp().Set(gf.Vec3d(0, 0, 0.86))
    guide.AddScaleOp().Set(gf.Vec3f(0.52, 0.75, 1.72))
    path.write_text(stage.GetRootLayer().ExportToString())


def _survey(scene: Path, revision: str, destination: Path) -> None:
    with ExitStack() as stack:
        plant = surveyed_plant(stack, SimSceneConfig(usd=reviewed_usd(scene, revision)))
        model = plant.backend.model
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        geometry = RayScene(model, data, (0, 3), range(1, model.nbody))
        sensor = sim_mid360(geometry, seed=13)
        scans = []
        for x in np.linspace(0, 1, 4):
            for y in (-0.5, 0.0, 0.5):
                for yaw in (0, np.pi):
                    origin = np.array([x, y, 1.255])
                    optical = Rotation.from_euler("ZYX", [yaw, 0.07, np.pi]).as_matrix()
                    points = sensor.cast(origin, optical, int(POINT_RATE // 5))
                    scans.append(points @ optical.T + origin)
        np.save(destination, np.concatenate(scans).astype(np.float32), allow_pickle=False)


def make_plan(
    root: Path,
    *,
    require_drive_margin: bool = False,
    placement_tolerance_m: float = 0.025,
    register_heights: bool = False,
) -> Path:
    """Generate an independent fixture and a small software smoke test."""
    root = root.resolve()
    root.mkdir(parents=True, exist_ok=False)
    scene = root / "room.usda"
    survey = root / "map.npy"
    _station(scene)
    revision = scene_revision(scene_usd(scene).with_hashes())
    _survey(scene, revision, survey)
    site = PackingSite(
        roles=TransferRoles(
            item="crate",
            item_name="Blue crate",
            source="bench",
            source_name="Bench",
            destination="counter",
        ),
        source=_SOURCE,
        destination=_GOAL,
        mark_xy_m=(0.0, 0.0),
        goal_xy_m=(1.41, 0.0),
        tote_m=(0.29, 0.193, 0.105),
        scene_sha256=revision,
        survey_sha256=digest(survey),
    )
    first = PackingConfig(
        site=site,
        bodies=_BODIES,
        scene=scene,
        survey=survey,
        seed=93,
        require_drive_margin=require_drive_margin,
        placement_tolerance_m=placement_tolerance_m,
        register_heights=register_heights,
        tote_xy_m=_BIN,
        loose_xy_m=_PICKUP,
        packed_offsets_m=_CONTENTS,
        delay_steps=1,
        pose_delay_ticks=1,
        image_delay_ticks=2,
        jaw_delay_ticks=1,
    )
    second = first.model_copy(
        update={"seed": 137, "bottle_mass_scale": 1.02, "depth_sigma_m": 0.001}
    )
    reserve = first.model_copy(
        update={"seed": 143, "tote_xy_m": (-0.453, -0.001), "bottle_mass_scale": 0.98}
    )
    cases = {"dev": [first, second], "heldout": [reserve]}
    plan = {
        split: [
            cfg.model_dump(mode="json", exclude={"output_root", "agent_artifacts"}) for cfg in group
        ]
        for split, group in cases.items()
    }
    encoded = (json.dumps(plan, indent=2, sort_keys=True) + "\n").encode()
    load_cases(encoded)
    out = root / "plan.json"
    out.write_bytes(encoded)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--require-drive-margin",
        action="store_true",
        help="Also require bounded command previews and no clipped body force after settling",
    )
    parser.add_argument(
        "--placement-mm",
        type=float,
        default=25.0,
        help="Maximum centre error for a settled delivery in mm, up to 25",
    )
    parser.add_argument(
        "--register-heights",
        action="store_true",
        help="Confirm both surfaces from the first 24 registered lidar scans",
    )
    args = parser.parse_args()
    print(
        make_plan(
            args.out,
            require_drive_margin=args.require_drive_margin,
            register_heights=args.register_heights,
            placement_tolerance_m=args.placement_mm / 1000,
        )
    )
