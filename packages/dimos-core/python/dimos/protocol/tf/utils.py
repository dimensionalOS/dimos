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

"""tf frame ids: "/"-separated segments, each a valid USD prim name, so any frame can also be a prim."""

import re

# A USD prim name (Tf identifier): an ASCII letter or underscore, then letters, digits or underscores.
_SEGMENT = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_FIRST = re.compile(r"[A-Za-z_]")
_REST = re.compile(r"[A-Za-z0-9_]")


def check_frame_path(path: str, what: str) -> None:
    """Raise if ``path`` is not "/"-separated USD prim names, naming ``what`` it is and the bad segment."""
    for segment in path.split("/"):
        if _SEGMENT.fullmatch(segment):
            continue
        if not segment:
            problem = "it has an empty segment (empty, or a leading, trailing or doubled '/')"
        else:
            index, char = next(
                (index, char)
                for index, char in enumerate(segment)
                if not (_FIRST if index == 0 else _REST).fullmatch(char)
            )
            where = "starts with" if index == 0 else f"has at position {index}"
            problem = f"its segment {segment!r} {where} {char!r}; a segment is a letter or '_', then letters, digits or '_'"
        raise ValueError(f"{what} {path!r} cannot be a tf frame: {problem}")
