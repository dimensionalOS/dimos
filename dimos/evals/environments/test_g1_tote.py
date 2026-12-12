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

import json

import pytest

from dimos.evals.environments.g1_tote import ToteEnvironment


def test_old_protocol_cannot_silently_run_changed_tote_geometry(tmp_path):
    protocol = tmp_path / "protocol.json"
    protocol.write_text(json.dumps({"version": 1}))
    output = tmp_path / "artifacts"
    environment = ToteEnvironment(
        protocol_path=protocol, output_root=output, tote_scale=(0.75, 2 / 3, 0.75)
    )
    with pytest.raises(ValueError, match="declare a new geometry experiment"):
        environment.start([])
    assert not output.exists()
