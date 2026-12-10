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

"""The wrapper for a native module whose process is a Python :class:`NativeProcess`."""

from __future__ import annotations

from typing import Any, ClassVar

from dimos.core.native_module import NativeModule, native_rpc
from dimos.native_python.process import NativeProcess, rpc_names
from dimos.protocol.encode.cbor import TAG_TUPLE


class PythonNativeModule(NativeModule):
    """Set ``process_class`` to the process's class: each of its ``@rpc`` methods becomes a forwarding rpc here."""

    process_class: ClassVar[type[NativeProcess]]

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        process_class = vars(cls).get("process_class")
        for name in rpc_names(process_class) if process_class is not None else []:
            # A method the wrapper defines itself wins.
            if name not in vars(cls):
                setattr(cls, name, native_rpc(getattr(process_class, name)))

    def native_launch_section(self) -> dict[str, Any]:
        return {"python": {"tuple_tag": TAG_TUPLE}}
