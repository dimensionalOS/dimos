# Copyright 2026-2027 Dimensional Inc.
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

from __future__ import annotations

from typing import Protocol

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.spec.utils import Spec


class PointCloudBoxFilterSpec(Spec, Protocol):
    def set_box(
        self, name: str, pose: Pose, size: Vector3, frame_id: str | None = None
    ) -> bool: ...

    def clear_box(self, name: str) -> bool: ...


class RidingBoxFilterSpec(Spec, Protocol):
    def ride_box(self, name: str, pose: Pose, size: Vector3, frame_id: str) -> bool: ...

    def drop_box(self, name: str) -> bool: ...
