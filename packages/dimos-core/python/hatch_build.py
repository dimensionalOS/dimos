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

"""Writes dimos/msgs/raw/ from the message definitions before a wheel or an editable install is built."""

import importlib.util
from pathlib import Path
from typing import Any

from hatchling.builders.hooks.plugin.interface import BuildHookInterface


class MessageClasses(BuildHookInterface):
    def initialize(self, version: str, build_data: dict[str, Any]) -> None:
        root = Path(self.root)
        # An sdist holds the definitions in msgs/, a checkout next to python/.
        messages = root / "msgs" if (root / "msgs").is_dir() else root.parent / "msgs"
        if not messages.is_dir():
            raise FileNotFoundError(f"{messages}: the message definitions are missing")
        # Loaded by path: importing dimos here would need its dependencies, which a build does not have.
        spec = importlib.util.spec_from_file_location(
            "generate_python", root / "dimos" / "messages" / "generate_python.py"
        )
        assert spec is not None and spec.loader is not None
        generator = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(generator)
        generator.generate(root / "dimos" / "msgs" / "raw", messages)
