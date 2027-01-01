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

import pytest

from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.navigation.go2.loop_closure.module import PGOVoxelMapper
from dimos.robot.unitree.go2.blueprints.smart.unitree_go2 import unitree_go2, unitree_go2_map
from dimos.robot.unitree.type.lidar import repair_stale_ts


@pytest.mark.parametrize(
    "blueprint", [unitree_go2, unitree_go2_map], ids=["unitree-go2", "unitree-go2-map"]
)
def test_the_mapper_repairs_the_lidar_timestamps(blueprint: MetaBlueprint) -> None:
    [mapper] = [bp for bp in blueprint.solidify().blueprints if bp.module is PGOVoxelMapper]
    assert mapper.kwargs["repair_lidar_ts"] is repair_stale_ts
