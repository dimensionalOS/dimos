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
import time

import pytest
from pytest_mock import MockerFixture
from structlog.testing import capture_logs

from dimos.core import transport_factory
from dimos.core.coordination.test_worker import SimpleModule
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.global_config import GlobalConfig
from dimos.core.resource_monitor.monitor import StatsMonitor
from dimos.protocol.encode.cbor import decode, encode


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


def test_dtop_publishes_each_workers_request_and_wakeup_stats(
    worker_manager: WorkerManagerPython, worker_config: GlobalConfig
) -> None:
    broadcast = transport_factory.make_transport.return_value.broadcast  # patched by the fixture
    proxy = worker_manager.deploy(SimpleModule, worker_config, {})
    try:
        published: list[dict] = []
        deadline = time.monotonic() + 15
        # Wait for a report that includes the deployed module and its probe.
        while time.monotonic() < deadline:
            published = broadcast.call_args.args[1]["workers"] if broadcast.called else []
            if (
                published
                and published[0]["modules"] == ["SimpleModule"]
                and published[0]["wakeup_max_ms"] is not None
            ):
                break
            time.sleep(0.1)
    finally:
        proxy.stop_rpc_client()

    (worker,) = published
    assert worker["modules"] == ["SimpleModule"]
    assert worker["cpu_requested"] == pytest.approx(0.1)
    assert worker["wakeup_max_ms"] >= worker["wakeup_p99_ms"] >= 0
    assert worker["probe_age_s"] >= 0


def test_no_wakeup_probe_runs_without_dtop(
    worker_manager: WorkerManagerPython, worker_config: GlobalConfig
) -> None:
    worker_config.dtop = False
    proxy = worker_manager.deploy(SimpleModule, worker_config, {})
    try:
        (worker,) = worker_manager.workers
        assert worker.wakeup_stats is None
    finally:
        proxy.stop_rpc_client()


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
