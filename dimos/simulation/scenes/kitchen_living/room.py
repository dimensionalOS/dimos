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

"""A kitchen/living room with movable totes and sorting objects."""

from typing import Literal, Self

from pydantic import Field, model_validator

from dimos.robot.assets.model import UsdModel
from dimos.sim2.scene import SimScene, SimSceneConfig, SpawnMounts, scene_usd
from dimos.utils.data import LfsPath
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

SCENE = LfsPath("kitchen_living_usd/apartment.usda")


class KitchenLivingConfig(SimSceneConfig):
    usd: UsdModel = Field(default_factory=lambda: scene_usd(SCENE))
    main_spawn: Literal["default", "tote_approach"] = "default"

    @model_validator(mode="after")
    def place_main_spawn(self) -> Self:
        if self.main_spawn == "tote_approach":
            pxr = load_pxr()
            layer = layer_from(
                pxr, self.usd.usd, "kitchen-living tote approach", self.usd.asset_root
            )
            stage = pxr.Usd.Stage.Open(layer)
            spawn = stage.GetPrimAtPath("/apartment/spawns/main")
            if not spawn:
                raise ValueError("Apartment scene has no main spawn")
            transform = pxr.Gf.Matrix4d(1)
            transform.SetRotate(pxr.Gf.Rotation(pxr.Gf.Vec3d(0, 0, 1), 180))
            transform.SetTranslateOnly(pxr.Gf.Vec3d(0.12, 0.08, 0))
            pxr.UsdGeom.Xformable(spawn).MakeMatrixXform().Set(transform)
            self.usd = UsdModel.from_layer(layer.ExportToString(), self.usd.source_path)
        return self


class KitchenLiving(SimScene):
    """Apartment with floor spawns and four independent, stackable totes."""

    config: KitchenLivingConfig
    mounts = SpawnMounts(SCENE)
