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

pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.robot.unitree.go2.blueprints.teleop_hosted import (
    teleop_hosted_go2_multicam,
    teleop_hosted_go2_transport,
)


@pytest.mark.parametrize("blueprint", [teleop_hosted_go2_transport, teleop_hosted_go2_multicam])
def test_the_stats_read_the_battery_of_the_go2(blueprint: MetaBlueprint) -> None:
    refs = resolve_module_refs(blueprint.solidify())

    assert refs["hostedstatsmodule", "robot"] == "go2connection"
