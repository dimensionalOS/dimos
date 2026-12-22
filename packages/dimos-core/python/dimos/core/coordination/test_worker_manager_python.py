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

from collections.abc import Iterator
from contextlib import ExitStack

import pytest
from pytest_mock import MockerFixture
from structlog.testing import capture_logs

from dimos.core.coordination.python_worker import PythonWorker
from dimos.core.coordination.test_worker import SimpleModule
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.global_config import GlobalConfig
from dimos.core.native_module import NativeModule
from dimos.core.resource_monitor.monitor import StatsMonitor
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.service.zenohservice import ZenohConfig


def test_autoscaled_workers_and_native_processes_share_one_memlock_budget(
    mocker: MockerFixture,
) -> None:
    class DedicatedNative(NativeModule):
        dedicated_worker = True

    cfg = GlobalConfig(n_workers=2, dtop=False, transport="zenoh")
    mocker.patch("sys.platform", "linux")
    mocker.patch("resource.getrlimit", return_value=(256 * 1024 * 1024,) * 2)
    mocker.patch("dimos.protocol.service.zenohservice.global_config", cfg)
    session = ZenohConfig(shm=True)
    assert "shm" not in session.to_wire()
    manager = WorkerManagerPython(cfg)
    mocker.patch.object(PythonWorker, "start_process")
    deploy = mocker.patch.object(PythonWorker, "deploy_module")
    mocker.patch("dimos.core.coordination.worker_manager_python.RPCClient")
    modules = [DedicatedNative, DedicatedNative, NativeModule]
    manager.plan_zenoh_memlock(modules)
    # Two dedicated slots grow the pool to four. All three native publishers
    # also have their own pools in addition to their Python wrappers.
    expected = (5 * 18 + 3 * 58) * 1024 * 1024
    assert cfg.zenoh_memlock_bytes == expected
    assert session.to_wire()["shm"] is False
    manager.deploy_parallel([(cls, cfg, {}) for cls in modules])
    assert len(manager.workers) == 4
    assert cfg.n_workers == 2
    assert [call.kwargs["zenoh_memlock_bytes"] for call in deploy.call_args_list] == [expected] * 3


@pytest.fixture
def worker_config() -> GlobalConfig:
    return GlobalConfig(n_workers=0, dtop=True)


@pytest.fixture
def worker_manager(
    worker_config: GlobalConfig, mocker: MockerFixture
) -> Iterator[WorkerManagerPython]:
    mocker.patch("dimos.core.transport_factory.make_transport", autospec=True)
    manager = WorkerManagerPython(worker_config)
    try:
        yield manager
    finally:
        manager.stop()


def test_dtop_logs_monitor_start_once(worker_manager: WorkerManagerPython) -> None:
    with capture_logs() as logs:
        worker_manager.start()
        worker_manager.start()

    assert [entry for entry in logs if entry["event"] == "Resource monitor started"] == [
        {
            "event": "Resource monitor started",
            "topic": "/resource_stats",
            "log_level": "info",
        }
    ]


def test_disabled_dtop_does_not_announce_monitor(
    worker_manager: WorkerManagerPython, worker_config: GlobalConfig
) -> None:
    worker_config.dtop = False

    with capture_logs() as logs:
        worker_manager.start()

    assert not any(entry["event"] == "Resource monitor started" for entry in logs)


def test_failed_monitor_start_does_not_announce_success(
    worker_manager: WorkerManagerPython, mocker: MockerFixture
) -> None:
    mocker.patch.object(StatsMonitor, "start", side_effect=RuntimeError("cannot start monitor"))

    with capture_logs() as logs, pytest.raises(RuntimeError, match="cannot start monitor"):
        worker_manager.start()

    assert not any(entry["event"] == "Resource monitor started" for entry in logs)


@pytest.mark.parametrize("deployment", ["deploy", "deploy_parallel", "deploy_fresh"])
@pytest.mark.parametrize("instance_name", [None, "robot/counter"])
def test_runs_do_not_share_module_rpcs(each_transport, deployment, instance_name):
    config = GlobalConfig(n_workers=1, viewer="none", transport=each_transport)
    kwargs = {"instance_name": instance_name}
    with ExitStack() as cleanup:
        managers = [WorkerManagerPython(g=config), WorkerManagerPython(g=config)]
        proxies = []
        for manager in managers:
            cleanup.callback(manager.stop)
            if deployment == "deploy_parallel":
                proxy = manager.deploy_parallel([(SimpleModule, config, kwargs)])[0]
            else:
                proxy = getattr(manager, deployment)(SimpleModule, config, kwargs)
            cleanup.callback(proxy.stop_rpc_client)
            proxies.append(proxy)
        first, second = proxies

        assert first.remote_name != second.remote_name
        assert first.instance_name == second.instance_name == (instance_name or "SimpleModule")
        assert first.increment() == 1
        assert second.increment() == 1
        assert first.get_counter() == 1

        # Module references sent into other workers retain the private address.
        restored = decode(encode(second))
        cleanup.callback(restored.stop_rpc_client)
        assert restored.increment() == 2
        assert first.get_counter() == 1

        # A fire-and-forget stop from one run must leave the other reachable.
        second.stop()
        managers[1].stop()
        assert first.increment() == 2

    assert kwargs == {"instance_name": instance_name}
