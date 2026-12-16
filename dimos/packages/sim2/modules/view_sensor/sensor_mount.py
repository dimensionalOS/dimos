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


from dataclasses import dataclass, replace
from typing import Any, Literal

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.packages.sim2.protocols.names import resolved


@dataclass(frozen=True)
class SensorMount:
    kind: Literal["camera", "lidar", "imu"]
    frame_id: str
    name: str
    # A camera's vertical field of view, degrees; a lidar or imu has none.
    fovy: float | None = None


def at_frame_prim(sensor: SensorMount, stage: Any) -> SensorMount:
    """``sensor`` placed at the prim its tf frame names in ``stage``: MuJoCo names a frame by its prim path, which a frame named on tf by a role need not share a leaf with."""
    from dimos.utils.usd_utils.frames import world_frame_prims

    prim = world_frame_prims(stage).get(sensor.frame_id)
    return sensor if prim is None else replace(sensor, frame_id=prim)


def mount_sensor(spec: mujoco.MjSpec, sensor: SensorMount) -> None:
    frame = sensor.frame_id
    # A lidar or imu named as a site the world already has reads that site, so there is nothing to place.
    if (
        sensor.kind != "camera"
        and resolved([s.name for s in spec.sites], sensor.name) == sensor.name
    ):
        return
    site, body, pos, quat = None, spec.worldbody, np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    if frame != "world":
        site_name = resolved([s.name for s in spec.sites], frame)
        body_name = resolved([b.name for b in spec.bodies], frame)
        site = spec.site(site_name) if site_name else None
        body = spec.body(body_name) if body_name else None
        if site is not None:
            compiled = spec.copy().compile()
            index = compiled.site(site_name).id
            body, pos, quat = site.parent, compiled.site_pos[index], compiled.site_quat[index]
        elif body is None:
            raise ValueError(
                f"no site or body {frame!r} to mount a {sensor.kind} on; this world has "
                f"{sorted(b.name for b in spec.bodies)[:8]}..."
            )
    name = sensor.name
    if sensor.kind == "camera":
        if sensor.fovy is None:
            raise ValueError(f"camera {name!r} has no fovy")
        optical = Rotation.from_quat(quat, scalar_first=True) * Rotation.from_euler("x", np.pi)
        body.add_camera(
            name=name, fovy=sensor.fovy, pos=pos, quat=optical.as_quat(scalar_first=True)
        )
    elif resolved([s.name for s in spec.sites], name) != name:
        body.add_site(name=name, rgba=(0, 0, 0, 0), pos=pos, quat=quat)
