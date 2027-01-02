# Author a measured workspace in Python

Use the [Real2Sim workflow](/packages/dimos-real2sim/docs/usage/real2sim.md) to prepare a survey and verify a
scene. The authoring API works with ordinary OpenUSD stages. Save the Python
program, measurement selections and assumptions with the survey. A simulation
consumer needs only the finished USDZ.

## Find a tool

Run `dimos real2sim tools` or call `list_tools()` from
`dimos.real2sim.scenes.author_tools`. Each entry includes an importable
module, function name, signature, docstring and source file. For a
[video-only survey](/packages/dimos-real2sim/python/dimos/real2sim/guides/video.txt),
use the triangulated marker corners or landmarks in the survey frame.
With LiDAR, start with the measurement functions in `dimos.real2sim.survey.measure`.

| Evidence | Fit | How to use it |
| --- | --- | --- |
| Selected returns | `crop`, `clusters` | Select metric XYZ bounds and separate groups in XY. Check touching items visually. |
| Planar face | `fit_plane`, `footprint` | Check the normal and residuals. Use a horizontal patch's center, span and yaw for a support. |
| Facing walls | `parallel_faces` | Measure inner and outer spans along each axis using the sensor resolution. |
| Rounded side | `fit_arc` | Measure the center and radius in several height bands. Review angular coverage and residuals. |

For example, after selecting a horizontal top face, inspect the fit before
committing dimensions to the scene program. The bounds here are illustrative.

```python skip
import numpy as np
from dimos.real2sim.survey.measure import crop, fit_plane, footprint

points = np.load("survey/points.npy")
top = crop(points, (-0.55, -0.3, 0.695), (0.55, 0.3, 0.705))
plane, patch = fit_plane(top), footprint(top)
print(plane.normal, plane.rms_m, patch.center, patch.span, patch.yaw)
```

A crop measures the visible portion. An occluded edge, symmetry assumption,
material choice or estimated mass needs its own evidence or an explicit note.

## Build and check an open assembly

Run this example in a fresh directory with the [Real2Sim environment](/packages/dimos-real2sim/docs/usage/real2sim.md#install) active.
It puts a turned part in a fixed bin. The dimensions, inertia and friction
are illustrative. Coordinates are in metres, angles in radians and colors
in linear RGB. Paths identify the same objects in the scene and in test reports.

```python skip
from pathlib import Path

from dimos.real2sim.scenes import author as a
from dimos.real2sim.scenes.package import pack_scene
from dimos.real2sim.scenes.passage import Passage, probe
from dimos.real2sim.scenes.usd_scene import scene_usd

stage = a.new_stage()
gray, blue = (0.45, 0.45, 0.45), (0.08, 0.25, 0.6)
a.support(stage, "/world/deck", (0, 0, 0.7), (1, 0.5), 0.03, gray)
tray = a.open_container(
    stage, "/world/bin", (0, 0, 0.7), (0.2, 0.15, 0.1), (0.18, 0.13), 0.01, gray
)
a.bind_friction(tray, "/world/polymer", 0.35)
item = a.round_profile(
    stage, "/world/item", (0, 0, 0.71), [(0, 0.025), (0.04, 0.025), (0.05, 0.018)], blue
)
a.body(item, mass_kg=0.1, center_z=0.023, inertia=(0.00004, 0.00004, 0.00003))
a.bind_solid_finishes(stage, {"Gray": (gray, 0.6, 0), "Blue": (blue, 0.4, 0)})
stage.GetRootLayer().Export("cell.usda")

receipt = pack_scene(Path("cell.usda"), Path("cell.usdz"))
scene = scene_usd(Path("cell.usdz").resolve())

def insertion(y: float) -> Passage:
    return Passage(
        subject="/world/item",
        support="/world/bin/base_contact",
        waypoints=((0, y, 0.9), (0, y, 0.72)),
    )

for y in (0, 0.05):
    result = probe(scene, insertion(y))
    assert result.scene_revision == receipt["scene_revision"]
    print(result.status, result.pair, result.support_contacts)
```

The centered release should settle on `base_contact`. Moving the same path
50 mm toward +Y should hit `y_plus_contact`. This checks the imported opening
and support for those paths. Grasping and stability during transport need
separate experiments.

In an existing `dimos real2sim workspace`, keep the measured selections in
`build.py`, export `scene.usda` and save a passage as
`probes/insert.json` using `insertion(0).model_dump_json(indent=2)`. Choose the
centered path for insertion. The offset path above is a deliberate failure.
Use `dimos real2sim review . initial` to package and check a workspace
revision against the same views, inventory and interaction plans.

### Change the geometry and appearance

- `support` places the origin at the top face. Use `patch.center`, `patch.span`
  and `yaw=patch.yaw` for a measured horizontal support. Add each leg with
  `solid_box` below the top, in the support's local frame.
- `open_container` takes the bottom center, full outside size, clear inside
  span and base thickness. Its five visible pieces each have a separate
  guide collider suffixed `_contact`. For unequal walls, use `transform` and
  place `solid_box` pieces individually.
- `round_profile` takes solid rings as local (height, radius) pairs. Repeat a
  height for a radial step. Constant-radius segments use analytic cylinders,
  tapers use separate convex meshes, and a narrow waist stays accessible.
  Pass a simpler profile via `contacts=` to omit decorative relief. A hollow
  opening needs separate wall contacts.
- `box`, `cylinder` and `turned` take a color for visible geometry or `None`
  for a guide collider. Use `bind_solid_finishes` to assign Preview Surface
  materials to matching solid colors. Use `painted_face` for a measured
  texture and UV repeats. Binding a matching solid finish removes its
  constant display color so subsequent material edits reach the camera.
  Leave per-vertex color sets on geometry that needs them.
- Use `painted_face(..., normal_map="grain.png", roughness_map="matte.png")`
  or `surface_maps(stage, material_path, normal_map="grain.png")` for
  textured Preview Surface materials. Use scene-relative files and the
  same UVs as albedo. Supply linear RGB tangent normals (+Y up, encoded
  in 0–1) and linear roughness in the red channel. Check the exported scene
  under a second light direction. Model lips, holes, mating surfaces and
  collision shapes explicitly. A shading normal cannot change depth or contact.
- For a translucent panel, set a constant `inputs:opacity` on its
  `UsdPreviewSurface`. Filament blends the panel into RGB. The depth
  pass still sees the panel surface. Model its collision shape separately.
- Add a `sphere_light` per emitter. Keep its absolute path for `relight`
  groups and choose whether it casts shadows.
- Call `body` on a group to give all its colliders one free body. Set the
  local center of mass, principal moments in kg m² and principal axes as a
  WXYZ quaternion. Inspect effective masses and sliding friction in the
  package receipt. For a Sim2 mount, use `spawn` with its local guide volume.

## Reuse a workspace helper

When a site needs a new measurement or assembly, put a documented public
function in `tools/rack.py` beside the scene program. Include an empty
`tools/__init__.py` to make the local Python package explicit.

```python skip
from dimos.real2sim.scenes import author as a
from dimos.utils.usd_utils.pxr import Stage

def shelves(stage: Stage, path: str, levels: list[float], color: a.Vec) -> None:
    """Add 600 by 300 mm shelves at the measured top heights in metres."""
    a.transform(stage, path)
    for index, height in enumerate(levels):
        a.support(stage, f"{path}/level_{index}", (0, 0, height), (0.6, 0.3), 0.02, color)
```

Run `dimos real2sim tools --workspace .` or `list_tools(Path("."))`.
Discovery reads top-level documented functions from `tools/*.py` without
importing the scripts. Names beginning with an underscore stay private.
Review the source and use `from tools.rack import shelves` in the scene
program. For another survey, reuse the helper with its tests and supply
the new measurements. Keep site-specific assumptions in the workspace.
