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

"""Load the registered blueprints of the arms in a test."""

from collections.abc import Mapping

import pytest

from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.packages import MissingPackageError
from dimos.robot.get_all_blueprints import get_blueprint_by_name


def registered_blueprint(name: str, choices: Mapping[str, str] | None = None) -> Blueprint:
    """The blueprint of that name. Skips where a package that it needs is not installed."""
    try:
        return autoconnect(get_blueprint_by_name(name)).solidify(choices=choices)
    except MissingPackageError as error:
        pytest.skip(str(error))
