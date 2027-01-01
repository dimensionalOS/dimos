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

"""Shared manipulation test fixtures."""

from collections.abc import Iterator

import pytest
from pytest_mock import MockerFixture

from dimos.manipulation._manipulation_test_helpers import ModuleFactory, started_modules


@pytest.fixture
def module_factory(mocker: MockerFixture) -> Iterator[ModuleFactory]:
    """Create started modules and stop every instance during fixture teardown."""
    with started_modules(mocker) as create:
        yield create
