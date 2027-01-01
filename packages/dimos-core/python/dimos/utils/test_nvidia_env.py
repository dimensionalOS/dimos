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

from pathlib import Path

import pytest

from dimos.utils import nvidia_env

# The first two lines of /etc/nv_tegra_release in nvidia-l4t-core 36.4.7 and 39.2.1.
R36 = (
    "# R36 (release), REVISION: 4.7, GCID: 42132812, BOARD: generic, EABI: aarch64, "
    "DATE: Thu Sep 18 22:54:44 UTC 2025\n# KERNEL_VARIANT: oot\n"
)
R39 = (
    "# R39 (release), REVISION: 2.1, GCID: 46758480, BOARD: generic, EABI: aarch64, "
    "DATE: Fri Aug  7 05:54:22 AM UTC 2026\n# KERNEL_VARIANT: oot\n"
)


@pytest.mark.parametrize(("content", "release"), [(R36, 36), (R39, 39)])
def test_l4t_release_is_read_from_the_release_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, content: str, release: int
) -> None:
    release_file = tmp_path / "nv_tegra_release"
    release_file.write_text(content)
    monkeypatch.setattr(nvidia_env, "_L4T_RELEASE_FILE", release_file)
    assert nvidia_env.l4t_release() == release


def test_l4t_release_is_none_off_a_jetson(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(nvidia_env, "_L4T_RELEASE_FILE", tmp_path / "nv_tegra_release")
    assert nvidia_env.l4t_release() is None
