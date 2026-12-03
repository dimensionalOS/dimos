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

from collections.abc import Callable
from pathlib import Path

import pytest

from dimos.robot import all_blueprints as merged

Install = Callable[[str, str], None]


@pytest.fixture
def install(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Install:
    """Makes a distribution of the given name and version look installed."""
    monkeypatch.syspath_prepend(tmp_path)

    def install(name: str, version: str) -> None:
        folder = tmp_path / f"{name.replace('-', '_')}-{version}.dist-info"
        folder.mkdir()
        (folder / "METADATA").write_text(
            f"Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n"
        )

    return install


def test_packages_of_different_versions_are_refused(install: Install) -> None:
    install("dimos-core", "0.1.0")
    install("dimos-mapping", "0.2.0")

    with pytest.raises(merged.MixedVersionsError) as error:
        merged._merge()

    assert str(error.value) == (
        "dimos-mapping 0.2.0 does not match dimos-core 0.1.0. "
        "All dimos packages need the same version: pip install dimos-mapping==0.1.0"
    )


def test_packages_of_one_version_are_merged(install: Install) -> None:
    install("dimos-core", "0.1.0")
    install("dimos-mapping", "0.1.0")

    assert merged._merge() == (merged.all_blueprints, merged.all_modules)
