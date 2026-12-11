# Copyright 2025-2026 Dimensional Inc.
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

from scipy.spatial.transform import Rotation

from dimos.control.sonic.webxr.retargeting import SMPL_WEBXR_JOINTS
from dimos.control.sonic.webxr.smpl import SMPL_PARENTS
from dimos.teleop.webxr.body_tracking import BodyJointPose, BodyTrackingSnapshot

_NVIDIA_PICO_ROTATION_OFFSET = Rotation.from_euler("y", 180.0, degrees=True)


def _webxr_global_rotations(
    local_rotations: dict[str, Rotation],
) -> dict[str, Rotation]:
    nvidia_global: list[Rotation] = []
    result: dict[str, Rotation] = {}
    for index, name in enumerate(SMPL_WEBXR_JOINTS[:22]):
        local = local_rotations.get(name, Rotation.identity())
        parent = SMPL_PARENTS[index]
        global_rotation = local if parent == -1 else nvidia_global[parent] * local
        nvidia_global.append(global_rotation)
        result[name] = global_rotation * _NVIDIA_PICO_ROTATION_OFFSET.inv()

    result[SMPL_WEBXR_JOINTS[22]] = nvidia_global[20] * _NVIDIA_PICO_ROTATION_OFFSET.inv()
    result[SMPL_WEBXR_JOINTS[23]] = nvidia_global[21] * _NVIDIA_PICO_ROTATION_OFFSET.inv()
    return result


def body_snapshot(
    *,
    capture_time_s: float = 10.0,
    rotations: dict[str, Rotation] | None = None,
    position_scale: float = 1.0,
    omitted: frozenset[str] = frozenset(),
) -> BodyTrackingSnapshot:
    global_rotations = _webxr_global_rotations(rotations or {})
    joints = {
        name: BodyJointPose(
            position=(
                position_scale * float(index),
                position_scale * float(2 * index),
                position_scale * float(-3 * index),
            ),
            orientation=(
                float(global_rotations[name].as_quat()[0]),
                float(global_rotations[name].as_quat()[1]),
                float(global_rotations[name].as_quat()[2]),
                float(global_rotations[name].as_quat()[3]),
            ),
        )
        for index, name in enumerate(SMPL_WEBXR_JOINTS)
        if name not in omitted
    }
    return BodyTrackingSnapshot(
        type="body_tracking_snapshot",
        capture_time_s=capture_time_s,
        frame_id="local-floor",
        joints=joints,
    )
