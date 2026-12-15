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


"""Nominal printed mounts and camera for the simulated workstation."""

from pydantic import BaseModel, ConfigDict, Field

from dimos.manipulation.grasping.tote import SMALL_SIZE
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.fiducial.rgbd import TagMount
from dimos.sim2.sensors.camera.config import CameraConfig

TAG_SIZE_M = 0.08
BODY_TAG = TagMount(marker_id=8, offset_m=(0, 0, 0.54))


def rim_tags(height: float) -> tuple[TagMount, TagMount]:
    """Two cards on a rigid bridge 5 mm above the rim in the simulated kit."""
    return (
        TagMount(marker_id=13, offset_m=(-0.10, 0, height + 0.005)),
        TagMount(marker_id=14, offset_m=(0.10, 0, height + 0.005)),
    )


RIM_TAGS = rim_tags(SMALL_SIZE[2])
DEFAULT_VIEW = CameraIntrinsics(width=896, height=1536, fx=700, fy=700, cx=447.5, cy=767.5)
DEFAULT_MOUNT = Registration(
    frame_id="workspace",
    optical_frame="overhead/camera/workspace_camera_optical",
    origin_m=(-0.48, 1.30, 3.0),
    rotation_xyzw=(1, 0, 0, 0),
    depth_bias_m=0,
)


def station_sensor(lens: CameraIntrinsics = DEFAULT_VIEW, hz: float = 40) -> CameraConfig:
    """Rectified, metric RGB-D camera on the fixed workspace mount."""
    return CameraConfig(
        frame_id="workspace_camera_optical",
        hz=hz,
        width=lens.width,
        height=lens.height,
        fx=lens.fx,
        fy=lens.fy,
        cx=lens.cx,
        cy=lens.cy,
        min_depth_m=0.1,
        max_depth_m=10,
    )


class OpticalNoise(BaseModel):
    """Fixed-seed capture errors. Jitter moves the entire image once per frame."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    seed: int = Field(default=1, ge=0)
    jitter_px: float = Field(default=0.05, ge=0, le=5)
    depth_sigma_m: float = Field(default=0.0007, ge=0, le=0.05)
    depth_bias_m: float = Field(default=0, ge=-0.05, le=0.05)
    missing_fraction: float = Field(default=0.02, ge=0, le=1)
    # A blackout produces blank images and no recycled observations.
    blackout_start_s: float | None = Field(default=None, ge=0)
    blackout_duration_s: float = Field(default=0, ge=0)
