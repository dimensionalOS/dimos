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

"""Task types for the stubs of control's tests."""

import pytest
from pytest_mock import MockerFixture

from dimos.control._control_test_helpers import STUB_CARDS
from dimos.control.tasks.registry import control_task_registry


@pytest.fixture
def stub_cards(mocker: MockerFixture) -> None:
    """Register ``STUB_CARDS`` for the test."""
    mocker.patch.dict(control_task_registry._bindings)
    mocker.patch.dict(control_task_registry._binding_sources)
    for task_type, card in STUB_CARDS.items():
        control_task_registry.register_bindings(task_type, **card)
