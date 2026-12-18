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

"""The view transform a stage's RenderSettings ask for, applied to a MuJoCo render: linear light in, display sRGB out."""

from collections.abc import Sequence
import functools
from pathlib import Path

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.modules.view_sensor.lights import (
    linear_to_srgb,
    render_settings,
    sky_bytes,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Omniverse's /rtx/post/tonemap/op numbers and the names a layer may use, as dimos-react reads them.
_RTX_TONE_MAPS = {0: "none", 1: "linear", 4: "filmic", 5: "filmic"}
_NAMED_TONE_MAPS = {
    "agx": "agx",
    "neutral": "neutral",
    "filmic": "filmic",
    "aces": "filmic",
    "acesfilmic": "filmic",
    "linear": "linear",
    "none": "none",
}
_CURVES = {"agx", "neutral", "linear", "none"}

# Khronos PBR Neutral's own definition (KhronosGroup/ToneMapping), not a tuning.
_START_COMPRESSION = 0.8 - 0.04
_DESATURATION = 0.15


def stage_tone_map(scene: Path) -> str | None:
    """The tone curve the stage's RenderSettings name, or None when it names none."""
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(scene))
    settings = render_settings(stage) if stage else None
    if not settings:
        return None
    prim = settings.GetPrim()
    op = prim.GetAttribute("omni:rtx:post:tonemap:op").Get()
    named = prim.GetAttribute("dimos:look:toneMap").Get()
    curve = _RTX_TONE_MAPS.get(int(op)) if op is not None else None
    curve = curve or (_NAMED_TONE_MAPS.get(str(named).lower()) if named is not None else None)
    if curve is not None and curve not in _CURVES:
        logger.warning(f"sim2: {curve} tone mapping is not implemented; showing it without a curve")
    return curve


def linear_textures(spec: mujoco.MjSpec, scene: Path) -> None:
    """Have MuJoCo decode each texture by the color space its UsdUVTexture declares."""
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(scene))
    declared: dict[str, str] = {}
    for prim in stage.Traverse() if stage else []:
        if prim.GetAttribute("info:id").Get() != "UsdUVTexture":
            continue
        asset = prim.GetAttribute("inputs:file").Get()
        if asset is not None and asset.resolvedPath:
            space = prim.GetAttribute("inputs:sourceColorSpace").Get()
            declared[str(Path(asset.resolvedPath).resolve())] = str(space or "auto")
    for texture in spec.textures:
        space = declared.get(str(Path(texture.file).resolve())) if texture.file else None
        if space is None:
            continue
        # MuJoCo loads every texture at 8 bits a channel, which USD's "auto" reads as sRGB.
        texture.colorspace = (
            mujoco.mjtColorSpace.mjCOLORSPACE_LINEAR
            if space == "raw"
            else mujoco.mjtColorSpace.mjCOLORSPACE_SRGB
        )


def light_headroom(model: mujoco.MjModel) -> float:
    """The most linear light any lit surface can send back, so a render scaled down by it never clips."""
    active = model.light_active.astype(bool)
    total = (model.light_ambient + model.light_diffuse + model.light_specular)[active].sum(axis=0)
    headlight = model.vis.headlight
    if headlight.active:
        total = total + headlight.ambient + headlight.diffuse + headlight.specular
    return max(
        1.0, float(np.max(total, initial=0.0)) + float(np.max(model.mat_emission, initial=0.0))
    )


def ambient_headroom(model: mujoco.MjModel) -> float:
    """The most linear light a surface lit by no light directly (ambient and emission alone) can send back."""
    active = model.light_active.astype(bool)
    total = model.light_ambient[active].sum(axis=0)
    headlight = model.vis.headlight
    if headlight.active:
        total = total + headlight.ambient
    return max(
        1.0, float(np.max(total, initial=0.0)) + float(np.max(model.mat_emission, initial=0.0))
    )


def merged_light(
    shade: NDArray[np.uint8], shade_headroom: float, lit: NDArray[np.uint8], lit_headroom: float
) -> NDArray[np.float32]:
    """Linear light from two 8-bit renders of one view: `shade` (ambient alone) plus what direct light `lit` adds above it."""
    ambient = shade.astype(np.float32) * np.float32(shade_headroom / 255.0)
    added = lit.astype(np.float32) * np.float32(lit_headroom / 255.0) - ambient
    # Below one of `lit`'s 8-bit steps, the difference is its rounding, not light.
    merged: NDArray[np.float32] = ambient + np.where(
        added > lit_headroom / 255.0, added, np.float32(0.0)
    )
    return merged


def scale_light(model: mujoco.MjModel, factor: float) -> None:
    """Multiply every source of light in the model by `factor`."""
    model.light_ambient *= factor
    model.light_diffuse *= factor
    model.light_specular *= factor
    model.mat_emission *= factor
    headlight = model.vis.headlight
    headlight.ambient, headlight.diffuse, headlight.specular = (
        headlight.ambient * factor,
        headlight.diffuse * factor,
        headlight.specular * factor,
    )


def show_sky(model: mujoco.MjModel, sky: NDArray[np.float32]) -> None:
    """Redraw the model's skybox as `sky`, the linear light `add_sky` takes, so it scales as its lights did."""
    texture = int(np.flatnonzero(model.tex_type == mujoco.mjtTexture.mjTEXTURE_SKYBOX)[0])
    start = int(model.tex_adr[texture])
    model.tex_data[start : start + sky.size] = sky_bytes(sky).ravel()


def pbr_neutral(color: NDArray[np.float32]) -> NDArray[np.float32]:
    """Khronos PBR Neutral on linear RGB (..., 3), as Blender's "Khronos PBR Neutral" view transform."""
    red, green, blue = (color[..., channel] for channel in range(3))
    low = np.minimum(np.minimum(red, green), blue)[..., None]
    toned: NDArray[np.float32] = color - np.where(
        low < 0.08, low - np.float32(6.25) * low * low, np.float32(0.04)
    )
    peak = np.maximum(np.maximum(toned[..., 0], toned[..., 1]), toned[..., 2])
    span = np.float32(1.0 - _START_COMPRESSION)
    with np.errstate(divide="ignore", invalid="ignore"):
        new_peak = 1.0 - span * span / (peak + span - np.float32(_START_COMPRESSION))
        toward_white = 1.0 - 1.0 / (np.float32(_DESATURATION) * (peak - new_peak) + 1.0)
        bright = peak >= _START_COMPRESSION
        # Below the knee the curve is the offset alone; past it, compressed and blended toward white.
        scale = np.where(bright, new_peak / peak * (1.0 - toward_white), np.float32(1.0))
    lift = np.where(bright, new_peak * toward_white, np.float32(0.0))
    toned *= scale[..., None]
    toned += lift[..., None]
    return toned


def srgb_bytes(linear: NDArray[np.float32]) -> NDArray[np.uint8]:
    """Linear light in [0, 1] encoded with the sRGB transfer curve, as 8-bit."""
    encoded: NDArray[np.uint8] = np.rint(linear_to_srgb(np.clip(linear, 0.0, 1.0)) * 255).astype(
        np.uint8
    )
    return encoded


_AGX = Path(__file__).parent / "assets" / "agx_base_srgb.npz"


def agx_tables() -> Path:
    """The .npz of Blender's "AgX Base sRGB" LUT (lut: 57^3 [r, g, b] -> Rec.1886 code value at 16 bits), its Linear Rec.709 -> E-Gamut matrix (rec709_to_egamut) and lg2 range (log2_range)."""
    from dimos.utils.usd_utils.lfs import pull_lfs_files

    # A clone that skips LFS smudging has the LUT as a pointer.
    pull_lfs_files([_AGX])
    return _AGX


@functools.cache
def _agx_base() -> tuple[NDArray[np.float32], NDArray[np.float32], NDArray[np.float32]]:
    """Blender's "AgX Base sRGB" LUT (57^3, [r, g, b] -> Rec.1886 code value), its Linear Rec.709 -> E-Gamut matrix and lg2 range."""
    stored = np.load(agx_tables())
    return (
        stored["lut"].astype(np.float32) / np.float32(65535),
        stored["rec709_to_egamut"].astype(np.float32),
        stored["log2_range"].astype(np.float32),
    )


def _tetrahedral(lut: NDArray[np.float32], point: NDArray[np.float32]) -> NDArray[np.float32]:
    """`lut` (N, N, N, 3) at `point` (..., 3) in [0, 1], interpolated tetrahedrally as OCIO does."""
    size = lut.shape[0]
    flat = lut.reshape(-1, 3)
    scaled = np.clip(point.reshape(-1, 3), 0.0, 1.0) * np.float32(size - 1)
    base = np.minimum(scaled.astype(np.int32), size - 2)
    fraction = scaled - base.astype(np.float32)
    red, green, blue = fraction[:, 0], fraction[:, 1], fraction[:, 2]
    corner = (base[:, 0] * size + base[:, 1]) * size + base[:, 2]
    step_red, step_green, step_blue = size * size, size, 1
    across = step_red + step_green + step_blue
    # The cell's low corner to its high one, stepping first along the axis with the largest fraction, last the smallest.
    first = np.where(
        (red >= green) & (red >= blue), step_red, np.where(green >= blue, step_green, step_blue)
    )
    last = np.where(
        (blue <= red) & (blue <= green), step_blue, np.where(green <= red, step_green, step_red)
    )
    high = np.maximum(np.maximum(red, green), blue)
    low = np.minimum(np.minimum(red, green), blue)
    mid = red + green + blue - high - low
    result: NDArray[np.float32] = np.take(flat, corner, axis=0) * (1.0 - high)[:, None]
    result += np.take(flat, corner + first, axis=0) * (high - mid)[:, None]
    result += np.take(flat, corner + across - last, axis=0) * (mid - low)[:, None]
    result += np.take(flat, corner + across, axis=0) * low[:, None]
    return result.reshape(point.shape)


def agx(color: NDArray[np.float32]) -> NDArray[np.float32]:
    """Blender's AgX view on linear Rec.709 (..., 3) as display sRGB in [0, 1]: its config.ocio "AgX Base Rec.1886" chain for an sRGB display."""
    # Linear Rec.709 -> E-Gamut, the lg2 allocation, AgX_Base_sRGB.cube (Blender 5.1's, at 16 bits), then Rec.1886's 2.4 power to sRGB.
    lut, to_egamut, (low, high) = _agx_base()
    egamut = color @ to_egamut.T
    stops = np.log2(np.maximum(egamut, np.float32(2.0) ** low))
    encoded = _tetrahedral(lut, (stops - low) / (high - low))
    # Rec.1886 to sRGB is one curve per channel, so it is looked up at 16 bits rather than computed per pixel.
    steps = _rec1886_to_srgb()
    index = np.rint(np.clip(encoded, 0.0, 1.0) * np.float32(steps.size - 1)).astype(np.int32)
    display_srgb: NDArray[np.float32] = steps[index]
    return display_srgb


@functools.cache
def _rec1886_to_srgb() -> NDArray[np.float32]:
    """Rec.1886's 2.4 power decoded and the sRGB transfer curve (IEC 61966-2-1) encoded, at every 16-bit code value."""
    light = np.linspace(0.0, 1.0, np.iinfo(np.uint16).max + 1, dtype=np.float64) ** 2.4
    return linear_to_srgb(light).astype(np.float32)


def toned(
    renders: Sequence[NDArray[np.uint8]], headrooms: Sequence[float], curve: str
) -> NDArray[np.uint8]:
    """The displayed image of one render of light scaled down by its headroom, or of a shade render and a lit one (see merged_light)."""
    if len(renders) == 1:
        return display(renders[0], headrooms[0], curve)
    (shade, lit), (shade_headroom, lit_headroom) = renders, headrooms
    return tone_mapped(merged_light(shade, shade_headroom, lit, lit_headroom), curve)


def display(render: NDArray[np.uint8], headroom: float, curve: str) -> NDArray[np.uint8]:
    """A render of light scaled down by `headroom`, back to linear light, tone mapped and sRGB encoded."""
    return tone_mapped(render.astype(np.float32) * np.float32(headroom / 255.0), curve)


def tone_mapped(linear: NDArray[np.float32], curve: str) -> NDArray[np.uint8]:
    """Linear light through `curve`, sRGB encoded."""
    if curve == "agx":
        return np.rint(np.clip(agx(linear), 0.0, 1.0) * 255).astype(np.uint8)
    return srgb_bytes(pbr_neutral(linear) if curve == "neutral" else linear)
