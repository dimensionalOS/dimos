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

from pathlib import Path

from dimos.codebase_checks.import_paths import module_name
from dimos.codebase_checks.package_boundaries import WHITELIST, crossings
from dimos.codebase_checks.sources import python_files
from dimos.core.packages import owner


def test_package_boundaries() -> None:
    files = python_files()
    errors = [f"No package owns {name}" for _, name in files if owner(module_name(name)) is None]
    actual = crossings(files)
    whitelist = {
        line for line in WHITELIST.read_text().splitlines() if line and not line.startswith("#")
    }
    for line in sorted(actual - whitelist):
        path, target = line.split(" -> ")
        source = owner(module_name(Path(path)))
        errors.append(f"{line} ({source} does not require {owner(target)})")
    errors.extend(f"Stale whitelist entry: {line}" for line in sorted(whitelist - actual))
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])
