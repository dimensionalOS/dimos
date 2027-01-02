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

from __future__ import annotations

from collections.abc import Callable
from functools import lru_cache, wraps
import importlib
from typing import TYPE_CHECKING, Any, ParamSpec, TypeVar

from dimos.visualization.rerun.constants import missing_viewer

if TYPE_CHECKING:
    from dimos.msgs.protocol import DimosMsg

Params = ParamSpec("Params")
ReturnType = TypeVar("ReturnType")


def needs_rerun(function: Callable[Params, ReturnType]) -> Callable[Params, ReturnType]:
    """Name what to install when a function that imports rerun finds no rerun.

    It converts the error of the import. It does not look for rerun before each call.
    """

    @wraps(function)
    def wrapper(*args: Params.args, **kwargs: Params.kwargs) -> ReturnType:
        try:
            return function(*args, **kwargs)
        except ModuleNotFoundError as error:
            if error.name != "rerun":
                raise
            raise ImportError(f"{function.__qualname__}() needs {missing_viewer()}") from error

    return wrapper


def lcm_msg_type(msg_name: str) -> type[Any]:
    """The generated class of a '<package>.<Type>' name; ImportError if no such message exists."""
    package, name = msg_name.split(".")
    lcm_type: type[Any] = getattr(importlib.import_module(f"dimos.msgs.raw.{package}.{name}"), name)
    return lcm_type


@lru_cache(maxsize=256)
def resolve_msg_type(type_name: str) -> type[DimosMsg] | None:
    """Resolve a message type name to its class.

    Args:
        type_name: Type name in format "module.ClassName" (e.g., "geometry_msgs.Vector3")

    Returns:
        The message class or None if not found.
    """
    try:
        module_name, class_name = type_name.rsplit(".", 1)
    except ValueError:
        return None

    # Try different import paths
    # First try the direct submodule path (e.g., dimos.msgs.geometry_msgs.Quaternion)
    # then fall back to the generated messages
    import_paths = [
        f"dimos.msgs.{module_name}.{class_name}",
        f"dimos.msgs.{module_name}",
        f"dimos.msgs.raw.{module_name}.{class_name}",
    ]

    for path in import_paths:
        try:
            module = importlib.import_module(path)
            return getattr(module, class_name)  # type: ignore[no-any-return]
        except (ImportError, AttributeError):
            continue

    return None
