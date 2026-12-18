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

"""Write a measured workbench in ordinary USD. Masses and finishes here are hypotheses."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
from typing import Any

import numpy as np
from parts import Vec, bind_solid_finishes, body, box, cylinder, painted_face, transform, turned
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdRender
from scipy.spatial.transform import Rotation

from dimos.simulation.scene_assets.fiducial import PrintedTag
from dimos.simulation.scenes.usd_scene import register_spawn_schema

# Material choices from fit photos, distinct from the measured shape.
OAK = (0.485, 0.353, 0.236)
END_GRAIN = (0.26, 0.185, 0.122)
STEEL = (0.46, 0.53, 0.54)
INK = (0.066, 0.092, 0.09)
TEAL = (0.052, 0.179, 0.178)
RED = (0.588, 0.17, 0.087)
CREAM = (0.58, 0.55, 0.46)
CEMENT = (0.37, 0.39, 0.38)
PLASTER = (0.66, 0.62, 0.54)
PAINT = (0.64, 0.658, 0.625)
BOARD = (0.034, 0.1, 0.11)
AMBER = (0.62, 0.34, 0.149)

# Linear base colour from comparing interior photo samples with the fit render.
# Roughness and metallic fraction are artist choices. The two tag inks match PrintedTag.
PALETTE: dict[str, tuple[Vec, float, float]] = {
    "Maple": (OAK, 0.68, 0.0),
    "EndGrain": (END_GRAIN, 0.62, 0.0),
    "BrushedSteel": (STEEL, 0.37, 0.72),
    "Graphite": (INK, 0.56, 0.0),
    "MouldedTeal": (TEAL, 0.42, 0.0),
    "RedLacquer": (RED, 0.37, 0.0),
    "Canvas": (CREAM, 0.81, 0.0),
    "Cement": (CEMENT, 0.91, 0.0),
    "Plaster": (PLASTER, 0.83, 0.0),
    "Paint": (PAINT, 0.73, 0.0),
    "Sign": (BOARD, 0.65, 0.0),
    "Amber": (AMBER, 0.54, 0.0),
    "Paper": ((0.97, 0.97, 0.97), 0.87, 0.0),
    "BlackInk": ((0.006, 0.006, 0.006), 0.76, 0.0),
}
Data = dict[str, Any]


def mounts(stage: Any, view: Data, floor: float) -> None:
    """A floor start and a calibrated pinhole preview. Both use standard Sim2 mounts."""
    for name, point, size, offset in (
        ("spawn", (0, -1.17, floor), (0.8, 0.8, 1.9), 0.95),
        ("review", view["center"], (0.15, 0.15, 0.15), 0.0),
    ):
        path = "/world/" + name
        frame = UsdGeom.Xform.Define(stage, path)
        frame.GetPrim().AddAppliedSchema("DimosSpawnAPI")
        frame.AddTranslateOp().Set(Gf.Vec3d(*point))
        if name == "spawn":
            frame.AddRotateZOp().Set(90.0)
        else:
            rot = Rotation.from_matrix(np.array(view["camera_from_world"]).T)
            frame.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
                Gf.Quatd(*rot.as_quat(scalar_first=True))
            )
        guide = UsdGeom.Cube.Define(stage, path + "/volume")
        guide.CreatePurposeAttr(UsdGeom.Tokens.guide)
        guide.CreateSizeAttr(1.0)
        guide.AddTranslateOp().Set(Gf.Vec3d(0, 0, offset))
        guide.AddScaleOp().Set(Gf.Vec3f(*size))
    fx, cx, cy, _ = view["intrinsics"]
    w, h = view["width"], view["height"]
    camera = UsdGeom.Camera.Define(stage, "/world/review/lens")
    camera.AddRotateXOp().Set(180.0)
    camera.CreateFocalLengthAttr(20.0)
    camera.CreateHorizontalApertureAttr(20 * w / fx)
    camera.CreateVerticalApertureAttr(20 * h / fx)
    camera.CreateHorizontalApertureOffsetAttr(20 * (cx - w / 2) / fx)
    camera.CreateVerticalApertureOffsetAttr(20 * (h / 2 - cy) / fx)
    settings = UsdRender.Settings.Define(stage, "/world/preview")
    settings.CreateResolutionAttr(Gf.Vec2i(w, h))
    settings.CreateCameraRel().SetTargets([camera.GetPath()])


def surroundings(stage: Any, data: Data) -> None:
    floor = data["floor"]["center_m"][2]
    wall = data["wall"]["center_m"][1]
    low, high = data["sides"]
    width = high - low
    transform(stage, "/world/Room")
    # Front and overhead bounds extend past the recorded view and are open.
    box(
        stage,
        "/world/Room/slab",
        (0, wall - 1.65, floor - 0.05),
        (width, 3.3, 0.1),
        CEMENT,
    )
    box(stage, "/world/Room/ground", (0, wall - 1.65, floor - 0.05), (width, 3.3, 0.1), None)
    for side, x in (("left", low - 0.05), ("right", high + 0.05)):
        box(
            stage,
            f"/world/Room/{side}",
            (x, wall - 1.65, 1.45),
            (0.1, 3.3, 2.9),
            PLASTER,
        )
        box(stage, f"/world/Room/{side}_solid", (x, wall - 1.65, 1.45), (0.1, 3.3, 2.9), None)
    box(stage, "/world/Room/back", (0, wall + 0.05, 1.45), (width, 0.1, 2.9), PAINT)
    box(stage, "/world/Room/back_solid", (0, wall + 0.05, 1.45), (width, 0.1, 2.9), None)
    box(stage, "/world/Room/plinth", (0, wall - 0.018, 0.04), (width, 0.036, 0.08), INK)
    trim = data["battens"]
    transform(stage, "/world/Slats")
    for i, (a, b) in enumerate(trim["sides"]):
        y = trim["front"]
        h = trim["top"] - 0.09
        box(
            stage,
            f"/world/Slats/oak_{i}",
            ((a + b) / 2, (y + wall) / 2, 0.09 + h / 2),
            (b - a, wall - y, h),
            OAK,
        )
    sign = data["sign"]
    l, _, z = sign["low"]
    r, _, top = sign["high"]
    y = sign["front"]
    transform(stage, "/world/Sign")
    box(
        stage,
        "/world/Sign/frame",
        ((l + r) / 2, (wall + y) / 2, (z + top) / 2),
        (r - l, wall - y, top - z),
        OAK,
    )
    box(
        stage,
        "/world/Sign/paint",
        ((l + r) / 2, y - 0.0004, (z + top) / 2),
        (r - l - 0.024, 0.001, top - z - 0.024),
        BOARD,
    )


def bench(stage: Any, data: Data) -> None:
    table = data["bench"]
    top = table["top"]
    bottom = table["bottom"]
    x1, x2 = table["x"]
    y1, y2 = table["y"]
    origin = ((x1 + x2) / 2, (y1 + y2) / 2, (top + bottom) / 2)
    size = x2 - x1, y2 - y1, top - bottom
    root = transform(stage, "/world/Bench")
    box(stage, "/world/Bench/ash", origin, size, END_GRAIN)
    box(stage, "/world/Bench/top", origin, size, None)
    lx, ly = table["legs_x"], table["legs_y"]
    for a in [0, 2]:
        for b in [0, 2]:
            x = (lx[a] + lx[a + 1]) / 2
            y = (ly[b] + ly[b + 1]) / 2
            w = lx[a + 1] - lx[a]
            d = ly[b + 1] - ly[b]
            name = f"/world/Bench/leg_{a}_{b}"
            box(stage, name, (x, y, bottom / 2), (w, d, bottom), INK)
            box(stage, name + "_solid", (x, y, bottom / 2), (w, d, bottom), None)
        box(
            stage,
            f"/world/Bench/brace_{a}",
            ((lx[a] + lx[a + 1]) / 2, 0, 0.141),
            (0.035, ly[2] - ly[1], 0.032),
            INK,
        )

    for label in data["labels"]:
        x, y, _ = label["xyz"]
        mount = transform(
            stage, f"{root.GetPath()}/label_{label['id']}", (x, y, top + 0.0026), label["yaw"]
        )
        PrintedTag(marker_id=label["id"], size_m=label["nominal_m"], offset_m=(0, 0, 0)).attach(
            mount
        )


def tray(stage: Any, data: Data, blocked: bool) -> None:
    t = data["tray"]
    path = "/world/Tray"
    prim = transform(stage, path, (t["x"], t["y"], data["bench"]["top"]), t["yaw"])
    w, d, h = t["width"], t["depth"], t["height"]
    clear_x, clear_y = t["opening"]
    b = t["base"]
    thickness_x, thickness_y = (w - clear_x) / 2, (d - clear_y) / 2
    # A uniform shell estimate. The individual pieces are one free body.
    mass = 0.52
    body(
        prim,
        mass,
        0.36 * h,
        (mass * (d * d + h * h) / 12, mass * (w * w + h * h) / 12, mass * (w * w + d * d) / 12),
    )
    box(stage, path + "/floor", (0, 0, b / 2), (w, d, b), TEAL)
    box(stage, path + "/base_contact", (0, 0, b / 2), (w, d, b), None)
    for key, sign in (("minus", -1), ("plus", 1)):
        x = sign * (w - thickness_x) / 2
        y = sign * (d - thickness_y) / 2
        for side, center, size in (
            ("end", (x, 0, (b + h) / 2), (thickness_x, clear_y, h - b)),
            ("long", (0, y, (b + h) / 2), (w, thickness_y, h - b)),
        ):
            name = f"{path}/{side}_{key}"
            # End the teal side at the underside of the dark lip.
            box(stage, name, (*center[:2], center[2] - 0.005), (*size[:2], size[2] - 0.010), TEAL)
            box(stage, name + "_contact", center, size, None)
        lip: Vec = (0, y + sign * 0.006, h - 0.005)
        box(stage, path + "/lip_" + key, lip, (w + 0.024, thickness_y + 0.012, 0.010), INK)
        box(
            stage,
            path + "/lip_contact_" + key,
            (0, sign * (d / 2 + 0.006), h - 0.005),
            (w + 0.024, 0.012, 0.010),
            None,
        )
        box(
            stage,
            path + "/rail_contact_" + key,
            (sign * (w / 2 + 0.006), 0, h - 0.005),
            (0.012, d, 0.010),
            None,
        )
        box(
            stage,
            path + "/grip_contact_" + key,
            (sign * (w / 2 + 0.012), 0, h - 0.023),
            (0.024, 0.118, 0.023),
            None,
        )
        box(
            stage,
            path + "/rail_" + key,
            (x + sign * 0.006, 0, h - 0.005),
            (thickness_x + 0.012, clear_y, 0.010),
            INK,
        )
        box(
            stage,
            path + "/grip_" + key,
            (sign * (w / 2 + 0.012), 0, h - 0.023),
            (0.024, 0.118, 0.023),
            STEEL,
        )
    box(stage, path + "/label", (0, -d / 2 - 0.0006, 0.069), (0.085, 0.0012, 0.031), CREAM)
    if blocked:
        # Deliberate negative control, optically indistinguishable from an open bin.
        box(stage, path + "/false_lid", (0, 0, h - 0.003), (clear_x, clear_y, 0.006), None)


def containers(stage: Any, data: Data, errors: bool) -> None:
    top = data["bench"]["top"]
    f = data["bottle"]
    x, y = f["center_xy_m"]
    h, r = f["height"], f["radius_m"]
    path = "/world/Bottle"
    prim = transform(stage, path, (x + (0.11 if errors else 0), y, top))
    mass = 0.34
    i = mass * (3 * r * r + h * h) / 12
    body(prim, mass, 0.46 * h, (i, i, mass * r * r / 2))
    cylinder(stage, path + "/lower", r, 0, h * 0.74, None)
    cylinder(stage, path + "/upper", r * 0.78, h * 0.74, h, None)
    cylinder(stage, path + "/foot", r * 0.98, 0, 0.016, INK)
    # Profile ratios come from the visible steps in successive radial sections.
    profile = [
        (0.695, 1),
        (0.72, 0.99),
        (0.74, 0.94),
        (0.78, 0.93),
        (0.80, 0.84),
        (0.825, 0.82),
    ]
    turned(stage, path + "/bottom", [(h * 0.05, r * 0.96), (h * 0.065, r), (0.038, r)], RED)
    for index, z in enumerate((0.038, 0.045)):
        turned(stage, f"{path}/stripe_{index}", [(z, r), (z + 0.0025, r)], CREAM)
    turned(stage, path + "/band", [(0.0405, r), (0.045, r)], RED)
    turned(stage, path + "/lacquer", [(0.0475, r), *((z * h, k * r) for z, k in profile)], RED)
    cylinder(stage, path + "/collar", r * 0.72, 0.825 * h, 0.86 * h, STEEL)
    turned(
        stage,
        path + "/cap",
        [(0.85 * h, 0.71 * r), (0.86 * h, 0.74 * r), (0.97 * h, 0.74 * r), (0.99 * h, 0.71 * r)],
        INK,
        ribs=32,
    )
    cylinder(stage, path + "/button", r * 0.61, 0.983 * h, h, STEEL)
    if errors:
        return
    f = data["spool"]
    x, y = f["center_xy_m"]
    h, r = f["height"], f["radius_m"]
    path = "/world/Spool"
    prim = transform(stage, path, (x, y, top))
    mass = 0.09
    i = mass * (3 * r * r + h * h) / 12
    body(prim, mass, h / 2, (i, i, mass * r * r / 2))
    cylinder(stage, path + "/contact", r, 0, h, None)
    turned(
        stage,
        path + "/case",
        [(0, r * 0.94), (0.003, r), (0.77 * h, r), (0.82 * h, 0.93 * r)],
        AMBER,
    )
    cylinder(stage, path + "/seal", r * 0.75, 0.82 * h, 0.92 * h, INK)
    cylinder(stage, path + "/push", r * 0.54, 0.92 * h, h, STEEL)


def light(stage: Any, name: str, eye: Vec, exposure: float, color: Vec, shadow: bool) -> None:
    lamp = UsdLux.SphereLight.Define(stage, "/world/" + name)
    lamp.AddTranslateOp().Set(Gf.Vec3d(*eye))
    lamp.CreateRadiusAttr(0.05)
    lamp.CreateColorAttr(Gf.Vec3f(*color))
    lamp.CreateIntensityAttr(1)
    lamp.CreateExposureAttr(exposure)
    UsdLux.ShadowAPI.Apply(lamp.GetPrim()).CreateShadowEnableAttr(shadow)


def write(folder: Path, name: str, data: Data) -> None:
    (folder / name).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def author(data: Data, survey: Path, folder: Path, textures: Path | None, errors: bool) -> None:
    folder.mkdir(parents=True)
    register_spawn_schema()
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/world").GetPrim())
    surroundings(stage, data)
    bench(stage, data)
    tray(stage, data, errors)
    containers(stage, data, errors)
    # Group samples of each broad source. Fit one power per group.
    groups: dict[str, list[str]] = {}
    for key, exposure, tint, eyes in (
        (
            "Window",
            1.3,
            (1.0, 0.945, 0.89),
            [(-1.85, -1.15, 2.4), (-1.85, -0.45, 2.25), (-1.85, 0.25, 2.6)],
        ),
        ("Fill", 1.4, (0.88, 0.94, 1.0), [(1.86, 0.85, 2.5), (0.7, 0.82, 2.74), (1.72, -0.3, 1.9)]),
        ("Bounce", 1.5, (1.0, 0.96, 0.89), [(0, -2.8, 1.4), (0, -2.9, 0.45)]),
    ):
        groups[key] = []
        for i, eye in enumerate(eyes):
            name = f"{key}_{i}"
            light(stage, name, eye, exposure, tint, key == "Window")
            groups[key].append("/world/" + name)

    photos = json.loads((survey / "photos.json").read_bytes())
    fit = photos["fit"]
    mounts(stage, photos["views"][fit[(len(fit) - 1) // 2]], data["floor"]["center_m"][2])
    selected = [*fit[::3], fit[-1]]
    table = data["bench"]
    x1, x2 = table["x"]
    y1, y2 = table["y"]
    h = table["top"]
    sign = data["sign"]
    l, _, z = sign["low"]
    r, _, u = sign["high"]
    rear = data["wall"]["center_m"][1]
    floor = data["floor"]["center_m"][2]
    left, right = data["sides"]
    areas: dict[str, Data] = {
        "plaster": dict(
            origin=(-0.85, rear, 0.805),
            right=(0.48, 0, 0),
            down=(0, 0, -0.335),
            tile=True,
            margin_m=0.006,
            width=240,
        ),
        "concrete": dict(
            origin=(0.84, 0.49, floor),
            right=(0.53, 0, 0),
            down=(0, -0.66, 0),
            tile=True,
            margin_m=0.008,
            width=296,
        ),
        "ash": dict(
            # Sample across the measured surface, above the row of paper tags.
            # The imported geometry occludes the loose objects' footprints.
            origin=(x1 + 0.026, y2 - 0.026, h),
            right=(x2 - x1 - 0.052, 0, 0),
            down=(0, -(y2 - y1) * 0.645, 0),
            tile=True,
            margin_m=0.006,
            width=1240,
            remove_shading=True,
        ),
        "sign": dict(
            origin=(l + 0.012, sign["front"] - 0.0012, u - 0.012),
            right=(r - l - 0.024, 0, 0),
            down=(0, 0, z - u + 0.024),
            width=960,
            remove_shading=False,
        ),
    }
    write(
        folder,
        "surfaces.json",
        {
            k: dict(**area, images=selected, tolerance_m=0.0013, min_coverage=0.25)
            for k, area in areas.items()
        },
    )
    if textures:
        material = json.loads((textures / "materials.json").read_bytes())["surfaces"]
        # Repeat material samples at their measured scale, including the
        # underside of movable objects' footprints. The sign is unique.
        bindings: dict[str, tuple[str, Vec, Vec, Vec]] = {
            "ash": (
                "/world/Bench/grain",
                (x1 + 0.001, y2 - 0.001, h + 0.0003),
                (x2 - x1 - 0.002, 0.0, 0.0),
                (0.0, y1 - y2 + 0.002, 0.0),
            ),
            "concrete": (
                "/world/Room/concrete",
                (left, rear, floor + 0.0005),
                (right - left, 0.0, 0.0),
                (0.0, -3.3, 0.0),
            ),
            "plaster": (
                "/world/Room/plaster",
                (left, rear - 0.0005, 2.9),
                (right - left, 0.0, 0.0),
                (0.0, 0.0, -2.9),
            ),
            "sign": (
                "/world/Sign/lettering",
                areas["sign"]["origin"],
                areas["sign"]["right"],
                areas["sign"]["down"],
            ),
        }
        for name, (path, origin, row, col) in bindings.items():
            asset = name + ".png"
            shutil.copyfile(textures / asset, folder / asset)
            width, height = material[name]["repeat_size_m"]
            repeat = (row[0] / width, abs(sum(col)) / height)
            painted_face(stage, path, origin, row, col, asset, repeat)
    bind_solid_finishes(stage, PALETTE)
    stage.GetRootLayer().Export(str(folder / "scene.usda"))
    write(
        folder,
        "lights.json",
        dict(
            images=fit[2::5],
            groups=groups,
            max_change_stops=4,
        ),
    )
    write(
        folder,
        "supports.json",
        {"/world/" + k: "/world/Bench/top" for k in ("Tray", "Bottle", "Spool")},
    )
    t = data["tray"]
    write(
        folder,
        "passage.json",
        dict(
            subject="/world/Bottle",
            support="/world/Tray",
            waypoints=[
                [t["x"], t["y"], h + t["height"] + 0.05],
                [t["x"], t["y"], h + t["base"] + 0.010],
            ],
        ),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dimensions", type=Path)
    parser.add_argument("survey", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--textures", type=Path)
    parser.add_argument(
        "--with-errors",
        action="store_true",
        help="Omit the spool, displace the flask and seal the bin with an invisible collider.",
    )
    args = parser.parse_args()
    author(
        json.loads(args.dimensions.read_bytes()),
        args.survey,
        args.output,
        args.textures,
        args.with_errors,
    )


if __name__ == "__main__":
    main()
