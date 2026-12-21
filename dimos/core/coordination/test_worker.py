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

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import os
import threading
import time
from typing import TYPE_CHECKING

import pytest
from pytest_mock import MockerFixture
from structlog.testing import capture_logs

from dimos.agents.annotation import skill
from dimos.core.coordination.python_worker import (
    Actor,
    MethodCallProxy,
    PythonWorker,
    _handle_request,
    _WorkerState,
)
from dimos.core.coordination.worker_manager_python import WorkerManagerPython
from dimos.core.coordination.worker_messages import UndeployModuleRequest
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.encode.cbor import decode, encode

if TYPE_CHECKING:
    from dimos.core.resource_monitor.stats import WorkerStats


class SimpleModule(Module):
    output: Out[Vector3]
    input: In[Vector3]

    counter: int = 0

    @rpc
    def start(self) -> None:
        pass

    @rpc
    def increment(self) -> int:
        self.counter += 1
        return self.counter

    @rpc
    def get_counter(self) -> int:
        return self.counter

    @rpc
    def read_global_robot_ip(self) -> str | None:
        return global_config.robot_ip

    @rpc
    def console_suppressed(self) -> bool:
        null = os.stat(os.devnull)
        return all(os.path.samestat(null, os.fstat(fd)) for fd in (1, 2))

    @rpc
    def unencodable(self) -> threading.Lock:
        return threading.Lock()

    @rpc
    def make_lock(self) -> None:
        self.lock = threading.Lock()


class AnotherModule(Module):
    value: int = 100

    @rpc
    def start(self) -> None:
        pass

    @rpc
    def add(self, n: int) -> int:
        self.value += n
        return self.value

    @rpc
    def get_value(self) -> int:
        return self.value


class ThirdModule(Module):
    multiplier: int = 1

    @rpc
    def start(self) -> None:
        pass

    @rpc
    def multiply(self, n: int) -> int:
        self.multiplier *= n
        return self.multiplier

    @rpc
    def get_multiplier(self) -> int:
        return self.multiplier


class HeavyModule(Module):
    dedicated_worker = True

    @rpc
    def start(self) -> None:
        pass


class AnotherHeavyModule(Module):
    dedicated_worker = True

    @rpc
    def start(self) -> None:
        pass


class BrokenModule(Module):
    def __init__(self, **kwargs) -> None:
        raise RuntimeError("cannot construct")


@pytest.fixture
def create_worker_manager():
    manager = None

    def _create(n_workers):
        nonlocal manager
        g = GlobalConfig(n_workers=n_workers)
        manager = WorkerManagerPython(g=g)
        manager.start()
        return manager

    yield _create

    if manager is not None:
        manager.stop()


def test_worker_manager_basic(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=2)
    module = worker_manager.deploy(SimpleModule, global_config, {})
    module.start()

    result = module.increment()
    assert result == 1

    result = module.increment()
    assert result == 2

    result = module.get_counter()
    assert result == 2

    module.stop()


def test_undeploy_keeps_instance_until_stop_succeeds(mocker: MockerFixture) -> None:
    module = mocker.Mock(spec=Module)
    module.stop.side_effect = [RuntimeError("stop failed"), RuntimeError("stop failed"), None]
    state = _WorkerState(instances={7: module}, worker_id=1)
    request = UndeployModuleRequest(module_id=7)

    for _ in range(2):
        with pytest.raises(RuntimeError, match="stop failed"):
            _handle_request(request, state)
        assert state.instances == {7: module}

    response = _handle_request(request, state)

    assert response.result is True
    assert state.instances == {}
    assert module.stop.call_count == 3


@pytest.mark.parametrize(
    "exitcode, expectation, remaining",
    [
        (None, pytest.raises(EOFError, match="worker pipe closed"), 1),
        (-15, nullcontext(), 0),
    ],
    ids=["unconfirmed-exit", "confirmed-exit"],
)
def test_undeploy_after_pipe_failure_requires_confirmed_worker_exit(
    mocker, monkeypatch, exitcode, expectation, remaining
):
    worker = PythonWorker()
    process = mocker.Mock(exitcode=None)
    conn = mocker.Mock()
    actor = Actor(conn, SimpleModule, worker.worker_id, 7, threading.Lock())
    monkeypatch.setattr(worker, "_process", process)
    monkeypatch.setattr(worker, "_conn", conn)
    monkeypatch.setattr(worker, "_modules", {7: actor})

    def disconnect():
        process.exitcode = exitcode
        raise EOFError("worker pipe closed")

    conn.recv_bytes.side_effect = disconnect

    with expectation:
        worker.undeploy_module(7)
    assert worker.module_count == remaining


def test_worker_manager_stops_workers_concurrently_and_only_once(mocker, monkeypatch):
    manager = WorkerManagerPython(g=GlobalConfig(n_workers=0))
    workers = [PythonWorker(), PythonWorker()]
    monkeypatch.setattr(manager, "_workers", workers)
    barrier = threading.Barrier(len(workers), timeout=2)
    finished = []

    def shutdown() -> None:
        barrier.wait()
        finished.append(True)

    shutdowns = [
        mocker.patch.object(worker, "shutdown", side_effect=shutdown) for worker in workers
    ]
    try:
        manager.stop()
        manager.stop()
        assert finished == [True, True]
        for stop in shutdowns:
            stop.assert_called_once_with()
        assert manager.workers == []
    finally:
        manager.stop()


def test_worker_shutdown_kills_and_reaps_a_process_that_ignores_terminate(mocker, monkeypatch):
    worker = PythonWorker()
    process = mocker.Mock()
    process.is_alive.side_effect = [True, True, False]
    monkeypatch.setattr(worker, "_process", process)

    worker.shutdown()
    worker.shutdown()

    process.terminate.assert_called_once_with()
    process.kill.assert_called_once_with()
    process.close.assert_called_once_with()
    assert process.join.call_count == 3
    assert worker.pid is None


def test_worker_shutdown_allows_slow_cleanup(mocker, monkeypatch):
    worker = PythonWorker()
    process = mocker.Mock()
    remaining = 6.5

    def join(timeout):
        nonlocal remaining
        remaining = max(0.0, remaining - timeout)

    process.join.side_effect = join
    process.is_alive.side_effect = lambda: remaining > 0
    monkeypatch.setattr(worker, "_process", process)

    worker.shutdown()

    process.terminate.assert_not_called()
    process.kill.assert_not_called()
    process.close.assert_called_once_with()
    assert worker.pid is None


def test_unencodable_rpc_result_raises_without_killing_the_worker(create_worker_manager):
    """An RPC result that cannot be encoded comes back as the error, not a dead worker."""
    worker_manager = create_worker_manager(n_workers=1)
    module = worker_manager.deploy(SimpleModule, global_config, {})
    module.start()

    with pytest.raises(TypeError, match="Cannot CBOR-encode"):
        module.unencodable()

    assert module.increment() == 1

    module.stop()


def test_unencodable_pipe_response_raises_without_killing_the_worker(create_worker_manager):
    """A response the worker pipe cannot encode errors out; the worker lives on."""
    worker_manager = create_worker_manager(n_workers=1)
    module = worker_manager.deploy(SimpleModule, global_config, {})
    module.start()
    module.make_lock()

    # Attribute access rides the pipe, unlike rpc calls, which ride the transport.
    with pytest.raises(RuntimeError, match="Cannot CBOR-encode"):
        module.actor_instance.lock  # noqa: B018

    assert module.increment() == 1

    module.stop()


def test_worker_inherits_host_global_config(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=1)
    host_config = GlobalConfig(robot_ip="10.11.12.13")
    module = worker_manager.deploy(SimpleModule, host_config, {})
    module.start()

    assert module.read_global_robot_ip() == "10.11.12.13"

    module.stop()


def test_worker_manager_multiple_different_modules(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=2)
    module1 = worker_manager.deploy(SimpleModule, global_config, {})
    module2 = worker_manager.deploy(AnotherModule, global_config, {})

    module1.start()
    module2.start()

    # Each module has its own state
    module1.increment()
    module1.increment()
    module2.add(10)

    assert module1.get_counter() == 2
    assert module2.get_value() == 110

    # Stop modules to clean up threads
    module1.stop()
    module2.stop()


def test_worker_manager_parallel_deployment(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=2)
    simple_kwargs = {}
    modules = worker_manager.deploy_parallel(
        [
            (SimpleModule, global_config, simple_kwargs),
            (AnotherModule, global_config, {}),
            (ThirdModule, global_config, {}),
        ],
    )

    assert len(modules) == 3
    assert simple_kwargs == {}
    module1, module2, module3 = modules

    # Start all modules
    module1.start()
    module2.start()
    module3.start()

    # Each module has its own state
    module1.increment()
    module2.add(50)
    module3.multiply(5)

    assert module1.get_counter() == 1
    assert module2.get_value() == 150
    assert module3.get_multiplier() == 5

    # Stop modules
    module1.stop()
    module2.stop()
    module3.stop()


def test_collect_stats(create_worker_manager):
    from dimos.core.resource_monitor.monitor import StatsMonitor

    manager = create_worker_manager(n_workers=2)
    module1 = manager.deploy(SimpleModule, global_config, {})
    module2 = manager.deploy(AnotherModule, global_config, {})
    module1.start()
    module2.start()

    # Use a capturing logger to collect stats via StatsMonitor
    captured: list[list[WorkerStats]] = []

    class CapturingLogger:
        def log_stats(self, coordinator, workers):
            captured.append(workers)

        def stop(self):
            pass

    monitor = StatsMonitor(manager, resource_logger=CapturingLogger(), interval=0.5)
    monitor.start()
    import time

    time.sleep(1.5)
    monitor.stop()

    assert len(captured) >= 1
    stats = captured[-1]
    assert len(stats) == 2

    for s in stats:
        assert s.alive is True
        assert s.pid > 0
        assert s.cpu_requested == pytest.approx(0.1)
        assert s.pss >= 0
        assert s.num_threads >= 1
        assert s.num_fds >= 0
        assert s.io_read_bytes >= 0
        assert s.io_write_bytes >= 0

    # At least one worker should report module names
    all_modules = [name for s in stats for name in s.modules]
    assert "SimpleModule" in all_modules
    assert "AnotherModule" in all_modules

    module1.stop()
    module2.stop()


def test_wakeup_probe_reports_to_the_parent_through_shared_memory():
    worker = PythonWorker(wakeup_probe=True)
    worker.start_process()
    try:
        deadline = time.monotonic() + 10
        sample = worker.wakeup_stats
        assert sample is not None
        while sample.max_ms is None and time.monotonic() < deadline:
            time.sleep(0.05)
            sample = worker.wakeup_stats
            assert sample is not None
        assert sample.max_ms is not None and sample.p99_ms is not None
        assert sample.max_ms >= sample.p99_ms >= 0
    finally:
        worker.shutdown()


def test_worker_pool_modules_share_workers(create_worker_manager):
    manager = create_worker_manager(n_workers=1)
    module1 = manager.deploy(SimpleModule, global_config, {})
    module2 = manager.deploy(AnotherModule, global_config, {})

    module1.start()
    module2.start()

    # Verify isolated state
    module1.increment()
    module1.increment()
    module2.add(10)

    assert module1.get_counter() == 2
    assert module2.get_value() == 110

    # Verify only 1 worker process was used
    assert len(manager._workers) == 1
    assert manager._workers[0].module_count == 2

    module1.stop()
    module2.stop()


@pytest.fixture
def manager_and_modules():
    """Fixture that tracks deployed modules and stops them on teardown."""
    manager = None
    modules = []

    def _create(n_workers):
        nonlocal manager
        g = GlobalConfig(n_workers=n_workers)
        manager = WorkerManagerPython(g=g)
        manager.start()
        return manager, modules

    yield _create

    for m in reversed(modules):
        m.stop()
    if manager is not None:
        manager.stop()


def test_health_check_alive_workers(manager_and_modules):
    manager, modules = manager_and_modules(n_workers=2)
    module = manager.deploy(SimpleModule, global_config, {})
    modules.append(module)
    module.start()

    assert manager.health_check() is True


@pytest.mark.parametrize("n_workers", [0, 2], ids=["automatic", "manual"])
def test_no_worker_starts_before_the_first_deploy(manager_and_modules, n_workers):
    manager, modules = manager_and_modules(n_workers=n_workers)

    assert manager.workers == []
    assert manager.health_check() is True

    module = manager.deploy(SimpleModule, global_config, {})
    modules.append(module)

    assert len(manager.workers) == 1
    assert module.increment() == 1


def _deploy_simple_modules(manager, modules, count):
    names = [f"simple{len(modules) + i}" for i in range(count)]
    specs = [(SimpleModule, global_config, {"instance_name": name}) for name in names]
    modules.extend(manager.deploy_parallel(specs))


def test_automatic_mode_sizes_the_pool_from_the_requests(manager_and_modules, mocker):
    mocker.patch("dimos.core.coordination.worker_manager_python.usable_cores", return_value=3)
    manager, modules = manager_and_modules(n_workers=0)

    # Six default requests of 0.1 need two workers under the budget of 0.5.
    _deploy_simple_modules(manager, modules, 6)
    assert [w.module_count for w in manager.workers] == [3, 3]
    assert [w.cpu_requested for w in manager.workers] == pytest.approx([0.3, 0.3])

    # Four more fit in the free room, an eleventh module does not.
    _deploy_simple_modules(manager, modules, 4)
    assert [w.module_count for w in manager.workers] == [5, 5]
    _deploy_simple_modules(manager, modules, 1)
    assert [w.module_count for w in manager.workers] == [5, 5, 1]


def test_automatic_mode_warns_when_the_cores_run_out(manager_and_modules, mocker):
    mocker.patch("dimos.core.coordination.worker_manager_python.usable_cores", return_value=1)
    manager, modules = manager_and_modules(n_workers=0)

    with capture_logs() as logs:
        _deploy_simple_modules(manager, modules, 6)

    assert [w.module_count for w in manager.workers] == [6]
    warnings = [entry for entry in logs if entry["log_level"] == "warning"]
    assert [entry["usable_cores"] for entry in warnings] == [1]
    assert "overcommitted" in warnings[0]["event"]


def test_undeploying_the_last_module_stops_the_worker(manager_and_modules):
    manager, _ = manager_and_modules(n_workers=0)
    first = manager.deploy(SimpleModule, global_config, {})
    second = manager.deploy(AnotherModule, global_config, {})
    (worker,) = manager.workers

    manager.undeploy(first)
    first.stop_rpc_client()
    assert manager.workers == [worker]
    assert worker.cpu_requested == pytest.approx(0.1)

    manager.undeploy(second)
    second.stop_rpc_client()
    assert manager.workers == []
    assert worker.pid is None


@pytest.mark.parametrize("deployment", ["deploy", "deploy_fresh"])
def test_a_failed_deploy_stops_the_worker_started_for_it(manager_and_modules, deployment):
    manager, modules = manager_and_modules(n_workers=0)

    with pytest.raises(RuntimeError, match="cannot construct"):
        getattr(manager, deployment)(BrokenModule, global_config, {})
    assert manager.workers == []

    # A worker that already runs a module survives a failed deploy on it.
    modules.append(manager.deploy(SimpleModule, global_config, {}))
    with pytest.raises(RuntimeError, match="cannot construct"):
        manager.deploy(BrokenModule, global_config, {})
    assert [w.module_names for w in manager.workers] == [["SimpleModule"]]


def test_shutdown_waits_for_a_deploy_in_progress(create_worker_manager, monkeypatch, request):
    manager = create_worker_manager(n_workers=1)
    started = threading.Event()
    stopping = threading.Event()
    release = threading.Event()
    start_process = PythonWorker.start_process
    workers = []

    def paused_start(worker, **kwargs):
        start_process(worker, **kwargs)
        request.addfinalizer(worker.shutdown)
        workers.append(worker)
        started.set()
        assert release.wait(5)

    def stop():
        stopping.set()
        manager.stop()

    monkeypatch.setattr(PythonWorker, "start_process", paused_start)
    with ThreadPoolExecutor(2) as pool:
        deploying = pool.submit(manager.deploy, SimpleModule, global_config, {})
        assert started.wait(5)
        shutting_down = pool.submit(stop)
        try:
            assert stopping.wait(5)
            assert not shutting_down.done()
        finally:
            release.set()
        deploying.result(timeout=10).stop_rpc_client()
        shutting_down.result(timeout=10)
    assert workers[0].pid is None
    assert manager.workers == []
    assert not manager.health_check()


def test_concurrent_deploys_share_one_manual_worker(manager_and_modules):
    manager, proxies = manager_and_modules(n_workers=1)
    barrier = threading.Barrier(2)

    def deploy(cls):
        barrier.wait(timeout=5)
        return manager.deploy(cls, global_config, {})

    with ThreadPoolExecutor(2) as pool:
        proxies.extend(pool.map(deploy, [SimpleModule, AnotherModule]))
    assert [worker.module_count for worker in manager.workers] == [2]


@pytest.mark.parametrize("existing", [False, True])
def test_rpc_client_failure_rolls_back_actor(manager_and_modules, mocker, existing):
    manager, proxies = manager_and_modules(n_workers=1)
    if existing:
        proxies.append(manager.deploy(SimpleModule, global_config, {}))
    mocker.patch(
        "dimos.core.coordination.worker_manager_python.RPCClient",
        side_effect=RuntimeError("cannot open RPC"),
    )

    with pytest.raises(RuntimeError, match="cannot open RPC"):
        manager.deploy(AnotherModule, global_config, {})

    assert [w.module_names for w in manager.workers] == ([["SimpleModule"]] if existing else [])


def test_later_worker_inherits_console_suppression(manager_and_modules):
    manager, proxies = manager_and_modules(n_workers=2)
    proxies.append(manager.deploy(AnotherModule, global_config, {}))
    manager.suppress_console()
    later = manager.deploy(SimpleModule, global_config, {})
    proxies.append(later)
    assert len(manager.workers) == 2
    assert later.console_suppressed()


def test_load_balancing_distributes_modules(manager_and_modules):
    manager, modules = manager_and_modules(n_workers=2)

    for _ in range(4):
        m = manager.deploy(SimpleModule, global_config, {})
        modules.append(m)
        m.start()

    # Each worker should have 2 modules (even distribution)
    counts = [w.module_count for w in manager._workers]
    assert counts == [2, 2]


def test_dedicated_worker_gets_own_process(manager_and_modules):
    # n_workers counts shared workers only. The dedicated one comes on top.
    manager, modules = manager_and_modules(n_workers=1)

    heavy = manager.deploy(HeavyModule, global_config, {})
    modules.append(heavy)
    heavy.start()

    for _ in range(3):
        m = manager.deploy(SimpleModule, global_config, {})
        modules.append(m)
        m.start()

    counts = sorted(w.module_count for w in manager._workers)
    # One worker hosts only the dedicated module; the other hosts the 3 light ones.
    assert counts == [1, 3]
    assert sum(1 for w in manager._workers if w.dedicated) == 1


@pytest.mark.parametrize("n_workers", [0, 2], ids=["automatic", "manual"])
def test_dedicated_modules_do_not_grow_the_shared_pool(manager_and_modules, n_workers):
    manager, modules = manager_and_modules(n_workers=n_workers)

    modules.extend(
        manager.deploy_parallel(
            [
                (HeavyModule, global_config, {}),
                (SimpleModule, global_config, {}),
                (AnotherHeavyModule, global_config, {}),
            ]
        )
    )

    assert sorted(w.module_names for w in manager.workers) == [
        ["AnotherHeavyModule"],
        ["HeavyModule"],
        ["SimpleModule"],
    ]
    assert sum(1 for w in manager.workers if w.dedicated) == 2

    # A later shared module never joins a dedicated worker, whatever its load.
    modules.append(manager.deploy(AnotherModule, global_config, {}))
    assert sorted(w.module_count for w in manager.workers if w.dedicated) == [1, 1]


class WarmedMsg:
    """Stand-in for a message type with heavy decode dependencies."""

    warmed_on: str | None = None  # thread name, set in the worker process

    @classmethod
    def lcm_warmup(cls) -> None:
        cls.warmed_on = threading.current_thread().name


class WarmedModule(Module):
    input: In[WarmedMsg]
    skills_built_on: str | None = None

    @rpc
    def start(self) -> None:
        pass

    @skill
    def wave(self) -> str:
        """Wave at the operator."""
        return "waved"

    def _build_skills(self):
        self.skills_built_on = threading.current_thread().name
        return super()._build_skills()

    @rpc
    def warmed_on(self) -> tuple[str | None, str | None]:
        return WarmedMsg.warmed_on, self.skills_built_on


class UnwarmedInputsModule(WarmedModule):
    warm_up_inputs = False


def _wait_for_warm_up(module) -> tuple[str | None, str | None]:
    # Skills are warmed up last, so once they are built the whole warm-up ran.
    deadline = time.monotonic() + 5
    while module.warmed_on()[1] is None and time.monotonic() < deadline:
        time.sleep(0.05)
    return module.warmed_on()


def test_deploy_warms_up_inputs_and_skills_on_a_background_thread(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=1)
    module = worker_manager.deploy(WarmedModule, global_config, {})
    module.start()

    assert _wait_for_warm_up(module) == ("warmup-WarmedModule", "warmup-WarmedModule")
    assert [s.func_name for s in module.get_skills()] == ["wave"]
    module.stop()


def test_module_can_opt_out_of_input_warm_up(create_worker_manager):
    worker_manager = create_worker_manager(n_workers=1)
    module = worker_manager.deploy(UnwarmedInputsModule, global_config, {})
    module.start()

    assert _wait_for_warm_up(module) == (None, "warmup-UnwarmedInputsModule")
    module.stop()


def test_actor_and_method_call_proxy_cross_processes_as_ids() -> None:
    actor = Actor(None, SimpleModule, worker_id=3, module_id=7, lock=threading.Lock())
    restored = decode(encode(MethodCallProxy(actor)))
    assert type(restored) is MethodCallProxy
    inner = restored._actor
    assert (inner._worker_id, inner._module_id) == (3, 7)
    assert inner._conn is None and inner._cls is None and inner._lock is None
