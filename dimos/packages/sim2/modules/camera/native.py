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

"""A native camera twin (./rust, sim2_camera): one process per camera that loads the world's USD once and draws it with wgpu each tick from its optical frame, the world's bodies posed from its observations."""

from threading import Thread
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.packages.sim2.protocols.scene import layer_file
from dimos.packages.sim2.protocols.sim import SimSensor, SimSensorConfig
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.lfs import pull_model_assets

logger = setup_logger()


class CameraLook(BaseModel):
    """How a camera draws the world."""

    model_config = ConfigDict(frozen=True, extra="forbid")

    # Lights cast shadows.
    shadows: bool = True
    # Texels on a side of the sun's shadow map; None: MuJoCo's (vis.quality.shadowsize).
    shadow_size: int | None = None
    # Samples a pixel, 1 or 4, for anti-aliasing; None: MuJoCo's (vis.quality.offsamples).
    samples: int | None = None
    # Materials show their textures.
    textures: bool = True
    # The tone curve over the light ("stage": the one the stage's RenderSettings name, else the raw light clipped at 1).
    tone_map: Literal["stage", "agx", "neutral", "linear", "none"] = "stage"
    # A light from the lens itself ("unlit": on only when the stage brings no lights of its own).
    headlight: Literal["on", "off", "unlit"] = "unlit"
    # Nothing nearer the lens than this many meters is drawn.
    near: float = 0.01
    # A sun (DistantLight) shines this many times its USD irradiance, as Blender 5.1 renders one (measured); another renderer to match may need another.
    sun_strength: float = 4.0
    # The stage's lamps (RectLight, DiskLight, SphereLight) light it too, unshadowed; off, its sun and dome alone light it.
    scene_lamps: bool = False


class NativeCameraConfig(NativeModuleConfig, SimSensorConfig):
    source_dir: str | None = "dimos/packages/sim2/modules/camera/rust"
    build_command: str | None = "nix build -L -f ../../../../../../native/rust dimos-sim2-camera"
    stdin_config: bool = True
    look: CameraLook = CameraLook()

    def camera(self, width: int, height: int, fovy: float, rate_hz: float) -> dict[str, Any]:
        """The native camera's own config: its lens and rate, when a frame is late, the AgX tables and its look."""
        import mujoco

        from dimos.packages.sim2.modules.view_sensor.look import agx_tables

        # MuJoCo's own defaults, which the camera draws as unless its look says otherwise.
        defaults = mujoco.MjSpec()
        quality, headlight = defaults.visual.quality, defaults.visual.headlight
        look = self.look.model_dump()
        look["shadow_size"] = look["shadow_size"] or quality.shadowsize
        look["samples"] = look["samples"] or quality.offsamples
        return {
            "optical_role": "camera_optical",
            "width": width,
            "height": height,
            "fovy": fovy,
            "rate_hz": rate_hz,
            "stamp_tolerance": 1 / rate_hz
            if self.stamp_tolerance is None
            else self.stamp_tolerance,
            "agx_lut": str(agx_tables()),
            "look": look,
            "mujoco": {
                "headlight_ambient": float(headlight.ambient[0]),
                "headlight_diffuse": float(headlight.diffuse[0]),
                "specular": float(defaults.add_material().specular),
                "drawn_groups": [bool(g) for g in mujoco.MjvOption().geomgroup],
                "slices": quality.numslices,
                "stacks": quality.numstacks,
            },
        }


class NativeCamera(NativeModule, SimSensor):
    """Its process draws once the world sends a frame and this hands it what the world said before it listened, and the world's USD."""

    config: NativeCameraConfig

    @native_rpc
    def load_world(self, snapshot: dict[str, Any], world_usd: str) -> None: ...

    @rpc
    def build(self) -> None:
        # Before its process (launched here, as it serves rpcs) serves its files, which name every mesh layer its USD references.
        pull_model_assets(self.config.usd)
        super().build()
        # The world answers once it is built, after every module started: asked off the caller's thread.
        Thread(target=self._join_world, name=f"{self.frame_id} world", daemon=True).start()

    def _join_world(self) -> None:
        if not self.wait_for_world():
            return
        try:
            self.load_world(
                self.world.snapshot(), str(layer_file(self.world.get_world_usd(), "world"))
            )
        except Exception:
            logger.exception(f"{self.frame_id}: the world never answered, so it draws nothing")
