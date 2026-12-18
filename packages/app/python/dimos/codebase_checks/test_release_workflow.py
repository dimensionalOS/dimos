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

"""release.yml publishes every public package, the folders packages/dimos-*/."""

import yaml

from dimos.constants import DIMOS_PROJECT_ROOT


def test_one_publish_step_per_public_package_and_core_first() -> None:
    workflow = yaml.safe_load((DIMOS_PROJECT_ROOT / ".github/workflows/release.yml").read_text())
    published = [
        step["with"]["packages-dir"]
        for step in workflow["jobs"]["publish"]["steps"]
        if step.get("uses", "").startswith("pypa/gh-action-pypi-publish@")
    ]
    packages = sorted(path.name for path in DIMOS_PROJECT_ROOT.glob("packages/dimos-*"))

    # A package without a step is built and never uploaded.
    assert sorted(published) == [f"dist/{package}" for package in packages]
    # Every other package requires core.
    assert published[0] == "dist/dimos-core"
