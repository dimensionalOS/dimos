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

from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.global_config import GlobalConfig
from dimos.protocol.pubsub.impl.webrtc.providers.broker import BrokerConfig
from dimos.teleop.hosted.blueprints.cloudflare import (
    teleop_hosted_go2_multicam,
    teleop_hosted_go2_transport,
    teleop_hosted_xarm6,
    teleop_hosted_xarm7,
)


@pytest.mark.parametrize(
    "blueprint",
    [
        teleop_hosted_go2_transport,
        teleop_hosted_go2_multicam,
        teleop_hosted_xarm6,
        teleop_hosted_xarm7,
    ],
)
def test_broker_streams_share_one_worker_in_a_running_coordinator(blueprint, mocker):
    bp = blueprint.solidify()
    broker_streams = {
        key for key, spec in bp.transport_map.items() if spec.config_cls is BrokerConfig
    }
    manager = WorkerManagerPython(GlobalConfig(n_workers=0))
    mocker.patch.object(PythonWorker, "start_process", autospec=True)
    mocker.patch("dimos.core.coordination.worker_manager_python.usable_cores", return_value=8)
    try:
        workers = manager._place([atom.module for atom in bp.active_blueprints])
        broker_workers = {
            worker
            for atom, worker in zip(bp.active_blueprints, workers, strict=True)
            for stream in atom.streams
            if (bp.remapping_map.get((atom.name, stream.name), stream.name), stream.type)
            in broker_streams
        }
        assert len(broker_workers) == 1
        assert len(set(workers)) > 1
    finally:
        manager.stop()
