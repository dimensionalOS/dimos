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

"""release.yml publishes every public package, the folders packages/dimos-*/."""

import re
import sys

import yaml

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from dimos.constants import DIMOS_PROJECT_ROOT


def test_one_publish_step_per_public_package_after_the_packages_it_requires() -> None:
    workflow = yaml.safe_load((DIMOS_PROJECT_ROOT / ".github/workflows/release.yml").read_text())
    published = [
        step["with"]["packages-dir"].removeprefix("dist/")
        for step in workflow["jobs"]["publish"]["steps"]
        if step.get("uses", "").startswith("pypa/gh-action-pypi-publish@")
    ]
    packages = sorted(path.name for path in DIMOS_PROJECT_ROOT.glob("packages/dimos-*"))

    # A package without a step is built and never uploaded.
    assert sorted(published) == packages

    # The upload can stop at any step. What is on PyPI by then has to be installable, so
    # a package is uploaded after every package that it names, also in an extra.
    for package in packages:
        project = tomllib.loads(
            (DIMOS_PROJECT_ROOT / "packages" / package / "python/pyproject.toml").read_text()
        )["project"]
        requirements = project.get("dependencies", []) + [
            requirement
            for extra in project.get("optional-dependencies", {}).values()
            for requirement in extra
        ]
        names = {re.match(r"[A-Za-z0-9._-]+", requirement).group() for requirement in requirements}  # type: ignore[union-attr]
        for sibling in sorted(names & set(packages) - {package}):
            assert published.index(sibling) < published.index(package), (
                f"{package} is uploaded before {sibling}, which it requires"
            )
