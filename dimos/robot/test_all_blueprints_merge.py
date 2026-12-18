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

import pytest

from dimos.robot import all_blueprints as merged


@pytest.fixture
def installed_versions(monkeypatch: pytest.MonkeyPatch) -> dict[str, str]:
    versions = {"dimos-core": "0.1.0", "dimos-mapping": "0.1.0", "dimos-astar": "0.1.0"}
    monkeypatch.setattr(merged, "installed_version", versions.get)
    return versions


# dimos-astar has no registry file: it holds no blueprint, module or command.
@pytest.mark.parametrize("package", ["dimos-mapping", "dimos-astar"])
def test_packages_of_different_versions_are_refused(
    package: str, installed_versions: dict[str, str]
) -> None:
    installed_versions[package] = "0.2.0"

    with pytest.raises(merged.MixedVersionsError) as error:
        merged._merge()

    assert str(error.value) == (
        f"{package} 0.2.0 does not match dimos-core 0.1.0. "
        f"All dimos packages need the same version: pip install {package}==0.1.0"
    )


def test_packages_of_one_version_are_merged(installed_versions: dict[str, str]) -> None:
    assert merged._merge() == (merged.all_blueprints, merged.all_modules, merged.all_commands)
