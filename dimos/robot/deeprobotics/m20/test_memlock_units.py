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

"""The M20's dimos units must give zenoh an unlimited locked-memory limit."""

from pathlib import Path

import pytest

HERE = Path(__file__).parent


@pytest.mark.parametrize(
    "unit",
    ["onboard/install_dimos_host.sh", "controller/rust/service/m20-controller.service"],
)
def test_unit_sets_unlimited_memlock(unit: str) -> None:
    """Any finite LimitMEMLOCK makes zenoh shm drop large messages (64 MiB lost the Coordinator RPC)."""
    limits = [
        line for line in (HERE / unit).read_text().splitlines() if line.startswith("LimitMEMLOCK=")
    ]
    assert limits == ["LimitMEMLOCK=infinity"]
