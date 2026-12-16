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
"""What the coordinator would refuse at launch, found before anything starts.

Nothing is declared or implemented here for the checks themselves. Modules already type their
streams and module references, blueprints already carry ``requirements(...)`` and modules already
have ``check_dependencies``. This composes a case's blueprints with the modules a subject adds
and runs those same checks without starting anything.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint


def compose(environment: Sequence[str], subject: Sequence[str]) -> Blueprint | None:
    """The blueprint a case would launch with this subject, or None with no stack to launch."""
    from dimos.core.coordination.blueprints import autoconnect
    from dimos.robot.get_all_blueprints import get_by_name

    if not environment:
        return None
    composed: Any = autoconnect(*(get_by_name(name) for name in (*environment, *subject)))
    blueprint: Blueprint = composed.solidify() if hasattr(composed, "solidify") else composed
    return blueprint


def unmet(blueprint: Blueprint) -> tuple[str, ...]:
    """What this machine lacks to run the blueprint: its failed requirements and dependencies."""
    from dimos.core.coordination.module_coordinator import check_module_dependencies

    missing = [error for check in blueprint.requirement_checks if (error := check())]
    try:
        check_module_dependencies(blueprint)
    except ImportError as exc:
        missing.append(str(exc))
    return tuple(missing)


def check_wiring(blueprint: Blueprint) -> None:
    """Raise if a required module reference has no provider or a stream name has two types."""
    from dimos.core.coordination.module_coordinator import (
        resolve_module_refs,
        verify_no_name_conflicts,
    )

    verify_no_name_conflicts(blueprint)
    resolve_module_refs(blueprint)
