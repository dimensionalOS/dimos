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

"""cockpit(rpcs=[...]): the module RPCs a blueprint lets pages call."""

import pytest

from dimos.web.cockpit import Rpc, cockpit


def test_declarations_reach_the_bridge_config() -> None:
    blueprint = cockpit(rpcs=[Rpc("Navigator.plan_to"), Rpc("fleet/robot0/arm.move")])
    assert blueprint.blueprints[0].kwargs["rpcs"] == ("Navigator.plan_to", "fleet/robot0/arm.move")
    assert cockpit().blueprints[0].kwargs["rpcs"] == ()


@pytest.mark.parametrize(
    "name", ["plan_to", ".plan_to", "Navigator.", "Navigator._stop", "Navigator.plan-to", 7]
)
def test_a_declaration_names_one_public_method_of_one_instance(name: str) -> None:
    with pytest.raises(ValueError, match='Rpc needs "Instance.method"'):
        Rpc(name)


def test_a_lifecycle_method_is_refused() -> None:
    for name in ("Arm.stop", "fleet/robot0/arm.on_system_modules"):
        with pytest.raises(ValueError, match="cannot call a lifecycle method"):
            Rpc(name)


def test_a_long_name_is_refused() -> None:
    with pytest.raises(ValueError, match="longer than 256"):
        Rpc("N" * 250 + ".plan_to")


def test_duplicates_and_other_entries_are_refused() -> None:
    with pytest.raises(ValueError, match="duplicate Rpc declaration for 'Arm.move'"):
        cockpit(rpcs=[Rpc("Arm.move"), Rpc("Arm.move")])
    with pytest.raises(ValueError, match="rpcs entries must be Rpc"):
        cockpit(rpcs=["Arm.move"])  # type: ignore[list-item]
