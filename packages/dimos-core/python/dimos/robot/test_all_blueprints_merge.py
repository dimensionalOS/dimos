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

from importlib.metadata import PackageNotFoundError
from types import SimpleNamespace

import pytest

from dimos.robot import all_blueprints as merged


@pytest.fixture
def installed(monkeypatch: pytest.MonkeyPatch) -> dict[str, SimpleNamespace]:
    """An install where navigation pins two packages, one of them only for an extra."""
    packages = {
        "dimos-core": SimpleNamespace(version="0.1.0", requires=["dimos-cdrgen==0.3.0"]),
        "dimos-navigation": SimpleNamespace(
            version="0.1.0",
            requires=[
                "dimos-core==0.1.0",
                "dimos-astar==0.1.0",
                'dimos-mapping[tune]==0.1.0 ; extra == "tune"',
                "numpy>=2",
            ],
        ),
        "dimos-astar": SimpleNamespace(version="0.1.0", requires=None),
        "dimos-mapping": SimpleNamespace(version="0.1.0", requires=["dimos-core==0.1.0"]),
        # A library with a version of its own.
        "dimos-cdrgen": SimpleNamespace(version="0.3.0", requires=None),
    }

    def distribution(name: str) -> SimpleNamespace:
        if name not in packages:
            raise PackageNotFoundError(name)
        return packages[name]

    def installed_version(name: str) -> str | None:
        return packages[name].version if name in packages else None

    monkeypatch.setattr(merged, "distribution", distribution)
    monkeypatch.setattr(merged, "installed_version", installed_version)
    return packages


# Only navigation has a registry file here. It pins the other two.
@pytest.mark.parametrize("package", ["dimos-navigation", "dimos-astar", "dimos-mapping"])
def test_packages_of_different_versions_are_refused(
    package: str, installed: dict[str, SimpleNamespace]
) -> None:
    installed[package].version = "0.2.0"

    with pytest.raises(merged.MixedVersionsError) as error:
        merged._refuse_mixed_versions(["dimos-core", "dimos-navigation"])

    assert str(error.value) == (
        f"{package} 0.2.0 does not match dimos-core 0.1.0. "
        f"All dimos packages need the same version: pip install {package}==0.1.0"
    )


def test_packages_of_one_version_are_merged(installed: dict[str, SimpleNamespace]) -> None:
    assert merged._merge() == (
        merged.all_blueprints,
        merged.all_modules,
        merged.all_commands,
        merged.optional_imports,
    )
