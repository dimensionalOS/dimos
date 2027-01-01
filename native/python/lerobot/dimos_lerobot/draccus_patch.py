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

"""Let draccus read LeRobot's options on Python 3.14."""

from typing import Any

from draccus.wrappers import suppressing_argparse


def accept_union_argument_types() -> None:
    """Give argparse ``str`` for each type that it refuses.

    draccus passes each field's annotation to argparse as ``type``. Python 3.14 argparse
    refuses a type that is not callable, and a 3.14 ``Optional[...]`` is not. draccus decodes
    the value itself, so the argparse type is never used. Remove this when draccus supports
    Python 3.14.
    """
    for parser in (
        suppressing_argparse.SuppressingArgumentParser,
        suppressing_argparse._SuppressingArgumentGroup,
    ):
        original = parser.add_argument

        def add_argument(self: Any, *args: Any, _original: Any = original, **kwargs: Any) -> Any:
            if "type" in kwargs and not callable(kwargs["type"]):
                kwargs["type"] = str
            return _original(self, *args, **kwargs)

        parser.add_argument = add_argument  # type: ignore[method-assign]
