"""MuJoCo Filament bindings used by the scene camera."""

from collections.abc import Sequence
from typing import ClassVar

from mujoco import MjData, MjModel, MjvOption
import numpy as np
from numpy.typing import NDArray
from typing_extensions import Buffer

class PixelFormat:
    PIXEL_FORMAT_RGB8: ClassVar[PixelFormat]
    PIXEL_FORMAT_R32F: ClassVar[PixelFormat]

class DrawMode:
    DRAW_MODE_DEPTH: ClassVar[DrawMode]
    DRAW_MODE_SEGMENTATION_BY_ID: ClassVar[DrawMode]

class ContextConfig: ...
class SceneParams: ...
class RenderTarget: ...

class Context:
    def __init__(self, config: ContextConfig) -> None: ...
    def set_clear_color(self, color: Sequence[float] | NDArray[np.float32]) -> None: ...
    def create_scene(self, config: SceneParams) -> Scene: ...
    def create_render_target(self, config: RenderTargetConfig) -> RenderTarget: ...
    def render(self, req: Sequence[RenderRequest], read: Sequence[ReadRequest]) -> int: ...
    def wait_for_frame(self, frame: int) -> None: ...

class Scene:
    def configure_from_model(self, model: MjModel) -> None: ...
    def set_msaa(self, samples: int) -> None: ...

class ModelResources:
    def __init__(self, ctx: Context, model: MjModel) -> None: ...

class ModelLights:
    def __init__(self, scene: Scene, model_resources: ModelResources) -> None: ...
    def update(self, data: MjData) -> None: ...

class ModelRenderables:
    def __init__(self, scene: Scene, model_resources: ModelResources) -> None: ...
    def set_options(self, opt: MjvOption) -> None: ...
    def update(self, data: MjData) -> None: ...

class RenderTargetConfig:
    def __init__(
        self,
        width: int | None = ...,
        height: int | None = ...,
        color_format: PixelFormat | None = ...,
        depth_format: PixelFormat | None = ...,
    ) -> None: ...

class ReadRequest:
    def __init__(self, target: RenderTarget | None = ...) -> None: ...
    def set_buffer(self, buffer: Buffer) -> None: ...

class Camera:
    def __init__(
        self,
        pos: NDArray[np.float32] | None = ...,
        forward: NDArray[np.float32] | None = ...,
        up: NDArray[np.float32] | None = ...,
        frustum_center: float | None = ...,
        frustum_width: float | None = ...,
        frustum_bottom: float | None = ...,
        frustum_top: float | None = ...,
        frustum_near: float | None = ...,
        frustum_far: float | None = ...,
        orthographic: int | None = ...,
    ) -> None: ...

class Rect:
    left: int
    bottom: int
    width: int
    height: int

class RenderRequest:
    scene: Scene
    target: RenderTarget
    viewport: Rect
    camera: Camera
    post_processing: bool
    shadows: bool
    reflections: bool
    skybox: bool
    haze: bool
    headlight: bool
    headlight_intensity: float
    draw_mode: DrawMode
