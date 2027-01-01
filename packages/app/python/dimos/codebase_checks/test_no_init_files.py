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

from dimos.codebase_checks.sources import python_files
from dimos.constants import DIMOS_PROJECT_ROOT

# It joins the source folders of an install into one package and imports the porcelain lazily.
CORE_INIT = "packages/dimos-core/python/dimos/__init__.py"


def test_no_init_files():
    init_files = [
        path.relative_to(DIMOS_PROJECT_ROOT).as_posix()
        for path, name in python_files()
        if name.name == "__init__.py"
    ]
    if init_files != [CORE_INIT]:
        listing = "\n".join(f"  - {path}" for path in init_files)
        raise AssertionError(
            f"Found these __init__.py files:\n{listing}\n\n"
            f"There must be exactly one, {CORE_INIT}. Others are not allowed because "
            "they lead to unnecessary extraneous imports. Everything should be imported "
            "straight from the source module."
        )
