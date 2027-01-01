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

"""Every test module under dimos/e2e_tests carries an e2e routing marker.

The default suite (`uv run pytest`, the CI `tests` job) excludes `web_browser`
and `self_hosted_large`, and the daily `e2e` workflow selects them. An unmarked
file there would run on every PR instead.
"""

import re

from dimos.codebase_checks.sources import python_files

E2E_MARKER = re.compile(r"pytest\.mark\.(web_browser|self_hosted_large)\b")


def test_e2e_test_modules_are_marked() -> None:
    modules = [
        (path, name) for path, name in python_files() if name.match("dimos/e2e_tests/test_*.py")
    ]
    assert modules, "found no test module under dimos/e2e_tests; the check is broken"
    unmarked = [
        str(name) for path, name in modules if not E2E_MARKER.search(path.read_text("utf-8"))
    ]
    assert not unmarked, (
        f"e2e test modules without a web_browser or self_hosted_large marker: {unmarked}. "
        "Tests under dimos/e2e_tests run in the daily e2e workflow only."
    )
