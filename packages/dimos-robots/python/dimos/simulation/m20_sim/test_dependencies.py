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

import pytest

from dimos.simulation.m20_sim.world import SimM20World


def test_the_world_asks_for_onnx_runtime_before_it_starts(mocker) -> None:
    mocker.patch("dimos.simulation.m20_sim.world.find_spec", return_value=None)
    with pytest.raises(ImportError, match=r"pip install 'dimos-robots\[onnx\]'"):
        SimM20World.check_dependencies()
