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
from __future__ import annotations

from contextlib import suppress
from dataclasses import dataclass
import multiprocessing
from multiprocessing.connection import Connection, wait
import os
import selectors
import signal
import struct
import sys
import threading
import time
import traceback
from typing import TYPE_CHECKING, Any

from dimos.constants import (
    DEFAULT_THREAD_JOIN_TIMEOUT,
    WORKER_DEPLOY_TIMEOUT,
    WORKER_REQUEST_TIMEOUT,
    WORKER_RESPONSE_TIMEOUT,
    WORKER_SHUTDOWN_TIMEOUT,
)
from dimos.core.coordination.process_lifecycle import is_pid_alive, process_identity
from dimos.core.coordination.worker_messages import (
    CallMethodRequest,
    DeployModuleRequest,
    GetAttrRequest,
    SetRefRequest,
    ShutdownRequest,
    SuppressConsoleRequest,
    UndeployModuleRequest,
    WorkerRequest,
    WorkerResponse,
)
from dimos.core.coordination.worker_watcher import POLL_PERIOD_S
from dimos.core.global_config import GlobalConfig, global_config
from dimos.core.process_output import (
    begin_shutdown,
    close_output,
    is_redirected,
    limit_output_of_exited,
    redirect_output,
)
from dimos.core.run_state import UNKNOWN_EXIT_CODE
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.pubsub.impl.webrtc.providers.spec import shutdown_all_providers
from dimos.utils.logging_config import setup_logger
from dimos.utils.sequential_ids import SequentialIds

if TYPE_CHECKING:
    from dimos.core.module import ModuleBase

logger = setup_logger()

# The tests look for this event in the log of a run.
WORKER_UNRESPONSIVE = "Worker did not answer in time, killing it"

_READ_SIZE = 1 << 16


def _send(conn: Connection, message: Any) -> None:
    conn.send_bytes(encode(message))


def _recv(conn: Connection) -> Any:
    return decode(conn.recv_bytes())


class ActorFuture:
    """Mimics Dask's ActorFuture - wraps a result with .result() method."""

    def __init__(self, value: Any) -> None:
        self._value = value

    def result(self, _timeout: float | None = None) -> Any:
        return self._value


class MethodCallProxy:
    """Proxy that wraps an Actor to support method calls returning ActorFuture.

    Used as the owner of RemoteOut/RemoteIn on the parent side so that calls like
    `owner.set_transport(name, value).result()` work through the pipe to the worker.
    """

    def __init__(self, actor: Actor) -> None:
        self._actor = actor

    def cbor_encode(self) -> Actor:
        return self._actor

    @classmethod
    def cbor_decode(cls, actor: Actor) -> MethodCallProxy:
        return cls(actor)

    def __getattr__(self, name: str) -> Any:
        # Don't intercept private/dunder attributes - they must follow normal lookup.
        if name.startswith("_"):
            raise AttributeError(name)

        def _call(*args: Any, **kwargs: Any) -> ActorFuture:
            result = self._actor._send_request_to_worker(
                CallMethodRequest(
                    module_id=self._actor._module_id,
                    name=name,
                    args=args,
                    kwargs=kwargs,
                )
            )
            return ActorFuture(result)

        return _call


class Actor:
    """Proxy that forwards method calls to the worker process."""

    def __init__(
        self,
        worker: PythonWorker | None,
        module_class: type[ModuleBase] | None,
        worker_id: int,
        module_id: int = 0,
    ) -> None:
        self._worker = worker
        self._cls = module_class
        self._worker_id = worker_id
        self._module_id = module_id

    def cbor_encode(self) -> dict[str, int]:
        """Only the ids cross a process boundary.

        The worker cannot, and the class would make every receiving process
        import the module and its dependencies; nothing reads it off an actor
        that crossed a process boundary.
        """
        return {"worker_id": self._worker_id, "module_id": self._module_id}

    @classmethod
    def cbor_decode(cls, data: dict[str, int]) -> Actor:
        return cls(None, None, data["worker_id"], data["module_id"])

    def _send_request_to_worker(self, request: WorkerRequest) -> Any:
        if self._worker is None:
            raise RuntimeError("Actor connection not available - cannot send requests")
        response = self._worker.send_request(request, WORKER_REQUEST_TIMEOUT)
        if response.error:
            if "AttributeError" in response.error:  # TODO: better error handling
                raise AttributeError(response.error)
            raise RuntimeError(f"Worker error: {response.error}")
        return response.result

    def set_ref(self, ref: Any) -> ActorFuture:
        """Set the actor reference on the remote module."""
        result = self._send_request_to_worker(SetRefRequest(module_id=self._module_id, ref=ref))
        return ActorFuture(result)

    def __getattr__(self, name: str) -> Any:
        """Proxy attribute access to the worker process."""
        if name.startswith("_"):
            raise AttributeError(f"'{type(self).__name__}' object has no attribute '{name}'")

        return self._send_request_to_worker(GetAttrRequest(module_id=self._module_id, name=name))


# Global forkserver context. Using `forkserver` instead of `fork` because it
# avoids CUDA context corruption issues.
_forkserver_ctx: Any = None


def get_forkserver_context() -> Any:
    global _forkserver_ctx
    if _forkserver_ctx is None:
        _forkserver_ctx = multiprocessing.get_context("forkserver")
    return _forkserver_ctx


def reset_forkserver_context() -> None:
    """Reset the forkserver context. Used in tests to ensure clean state."""
    global _forkserver_ctx
    _forkserver_ctx = None


_worker_ids = SequentialIds()
_module_ids = SequentialIds()


class _Call:
    """A request to a worker, and the time by which its reply has to be complete."""

    def __init__(self, request: WorkerRequest, timeout: float) -> None:
        self.request = request
        self.timeout = timeout
        self.deadline = time.monotonic() + timeout


# Two threads that read the exit code of one process at once can turn it into 255: the
# second one finds the pipe from the forkserver empty. Starting a process reads the exit
# codes of all the others (`multiprocessing.process._cleanup`), so it takes the lock too.
_exit_code_lock = threading.Lock()


class PythonWorker:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._modules: dict[int, Actor] = {}
        self._instance_names: dict[int, str] = {}
        self._deployment_lock = threading.Lock()
        self._sending_deployment = False
        self._reserved: int = 0
        self._process: Any = None
        self._pid: int | None = None
        # Tells the process from a later one that got its PID.
        self._identity: str | None = None
        self._sentinel: int | None = None
        self._stop_requested = False
        self._conn: Connection | None = None
        self._worker_id: int = _worker_ids.next()
        self.dedicated: bool = False
        self._console_off = False
        # Why the coordinator killed the worker, if it did.
        self.kill_reason: str | None = None

    @property
    def module_count(self) -> int:
        return len(self._modules) + self._reserved

    @property
    def has_exited(self) -> bool:
        """Whether the child is confirmed dead, including an unreaped exit.

        An exit code alone does not confirm it. A worker that outlived the forkserver reads
        as exited with 255, and still runs.
        """
        code = self.exit_code
        return code is not None and not (code == UNKNOWN_EXIT_CODE and self._still_runs())

    @property
    def exit_code(self) -> int | None:
        """Negative for a signal. None while the process runs, and after `shutdown()`."""
        process = self._process
        if process is None:
            return None
        with _exit_code_lock:
            try:
                exit_code: int | None = process.exitcode
            except ValueError:
                # `shutdown()` closed the process on another thread.
                return None
        return exit_code

    @property
    def sentinel(self) -> int | None:
        """A handle that is ready once the process has exited.

        None once `shutdown()` asks for that exit. The handle is closed there.
        """
        return None if self._stop_requested else self._sentinel

    @property
    def _exit_sentinel(self) -> int:
        """The handle behind `sentinel`. A request still waits on it during `shutdown()`."""
        assert self._sentinel is not None, "Worker process not started"
        return self._sentinel

    @property
    def started_pid(self) -> int:
        """PID the process was started with. It stays when the process is gone."""
        assert self._pid is not None, "Worker process not started"
        return self._pid

    @property
    def pid(self) -> int | None:
        """PID of the worker process, or ``None`` if not alive."""
        if self._process is None:
            return None
        try:
            # Signal 0 just checks if the process is alive.
            pid: int | None = self._process.pid
            if pid is None:
                return None
            os.kill(pid, 0)
            return pid
        except OSError:
            return None

    @property
    def worker_id(self) -> int:
        return self._worker_id

    @property
    def module_names(self) -> list[str]:
        names = []
        # A copy, because a deploy on another thread adds to the dict.
        for actor in list(self._modules.values()):
            # Parent-side actors always carry their class; only copies that crossed a
            # process boundary drop it.
            assert actor._cls is not None
            names.append(actor._cls.__name__)
        return names

    @property
    def instance_names(self) -> list[str]:
        """The names its modules were deployed under.

        A worker that died keeps the names of the modules that died with it, also when one
        of them is undeployed or was only being deployed.
        """
        if self.has_exited:
            # A send or a rejection may still be returning on the deployer's
            # thread. Only the final snapshot needs to wait for its outcome.
            while not self._deployment_lock.acquire(timeout=DEFAULT_THREAD_JOIN_TIMEOUT):
                # An inherited pipe can keep a send blocked after the worker
                # dies. A request still being written has no confirmed name.
                if self._sending_deployment:
                    return list(self._instance_names.values())
            try:
                return list(self._instance_names.values())
            finally:
                self._deployment_lock.release()
        return list(self._instance_names.values())

    def reserve_slot(self) -> None:
        """Reserve a slot so _select_worker() sees the pending load."""
        self._reserved += 1

    def start_process(self, *, console_off: bool = False) -> None:
        """Start the worker. With `console_off` it prints to its file from the beginning."""
        self._console_off = console_off
        ctx = get_forkserver_context()
        parent_conn, child_conn = ctx.Pipe()
        # This end never blocks. A request waits for the pipe with its deadline instead.
        os.set_blocking(parent_conn.fileno(), False)
        self._conn = parent_conn

        self._process = ctx.Process(
            target=_worker_entrypoint,
            args=(child_conn, self._worker_id, console_off),
            daemon=True,
        )
        with _exit_code_lock:
            self._process.start()
        self._pid = self._process.pid
        self._identity = process_identity(self.started_pid)
        self._sentinel = self._process.sentinel
        child_conn.close()

    def deploy_module(
        self,
        module_class: type[ModuleBase],
        global_config: GlobalConfig = global_config,
        kwargs: dict[str, Any] | None = None,
    ) -> Actor:
        if self._conn is None:
            raise RuntimeError("Worker process not started")

        kwargs = dict(kwargs or {})
        module_id = _module_ids.next()
        kwargs["g"] = global_config

        request = DeployModuleRequest(module_id=module_id, module_class=module_class, kwargs=kwargs)
        try:
            payload = encode(request)
            with self._lock:
                if self._stop_requested:
                    raise RuntimeError("Cannot deploy to a stopping worker")
                # A constructor can kill the worker. Keep the name after a sent
                # request unless the reply confirms that deployment failed.
                with self._deployment_lock:
                    conn = self._conn
                    call = _Call(request, WORKER_DEPLOY_TIMEOUT)
                    self._sending_deployment = True
                    try:
                        self._write_frame(conn, call, payload)
                        self._instance_names[module_id] = (
                            kwargs.get("instance_name") or module_class.__name__
                        )
                    finally:
                        self._sending_deployment = False
                    response: WorkerResponse = decode(self._read_frame(conn, call))
                    if response.error:
                        del self._instance_names[module_id]
                        raise RuntimeError(f"Failed to deploy module: {response.error}")

            actor = Actor(self, module_class, self._worker_id, module_id)
            actor.set_ref(actor).result()

            self._modules[module_id] = actor
            logger.info(
                "Deployed module.",
                module=module_class.__name__,
                worker_id=self._worker_id,
                module_id=module_id,
            )
            return actor
        finally:
            self._reserved = max(0, self._reserved - 1)

    def send_request(self, request: WorkerRequest, timeout: float) -> WorkerResponse:
        """Send a request and wait for the reply. Both have to be done after `timeout` seconds.

        The time starts once the worker is free for the request. A worker takes one request
        at a time, and a request that waits behind a long deploy is not late.

        Raises EOFError at once if the worker stops first. A worker that does not answer in
        time is killed, and the call raises TimeoutError.
        """
        # Encode and decode outside the lock: an unencodable argument raises to the
        # caller, and a large result is decoded, without holding up the other modules
        # on this worker.
        payload = encode(request)
        with self._lock:
            if self._conn is None:
                raise RuntimeError("Worker process not started")
            call = _Call(request, timeout)
            self._write_frame(self._conn, call, payload)
            reply = self._read_frame(self._conn, call)
        response: WorkerResponse = decode(reply)
        return response

    def _write_frame(self, conn: Connection, call: _Call, payload: bytes) -> None:
        # The framing of `Connection.send_bytes`, because the worker reads with its other half.
        size = len(payload)
        header = struct.pack("!i", size) if size <= 0x7FFFFFFF else struct.pack("!iQ", -1, size)
        frame = memoryview(header + payload)
        while frame:
            try:
                frame = frame[os.write(conn.fileno(), frame) :]
            except BlockingIOError:
                self._wait_for_pipe(conn, call, selectors.EVENT_WRITE)

    def _read_frame(self, conn: Connection, call: _Call) -> bytes:
        (size,) = struct.unpack("!i", self._read_exactly(conn, call, 4))
        if size == -1:
            (size,) = struct.unpack("!Q", self._read_exactly(conn, call, 8))
        return self._read_exactly(conn, call, size)

    def _read_exactly(self, conn: Connection, call: _Call, size: int) -> bytes:
        data = bytearray()
        while len(data) < size:
            try:
                chunk = os.read(conn.fileno(), min(size - len(data), _READ_SIZE))
            except BlockingIOError:
                self._wait_for_pipe(conn, call, selectors.EVENT_READ)
                continue
            if not chunk:
                raise self._stopped_early(call)
            data += chunk
        return bytes(data)

    def _wait_for_pipe(self, conn: Connection, call: _Call, event: int) -> None:
        """Return once the pipe can be read, or written.

        Raises EOFError once the worker is gone. At the deadline of the call the worker is
        killed, and this raises TimeoutError.
        """
        # Not epoll, which refuses a sentinel that `shutdown()` closed. poll reports it as ready.
        with selectors.PollSelector() as selector:
            selector.register(conn, event)
            # Ready once the worker exited. It also is once the forkserver did, and the
            # worker can outlive that.
            selector.register(self._exit_sentinel, selectors.EVENT_READ)

            def ready(timeout: float) -> list[Any]:
                return [key.fileobj for key, _ in selector.select(timeout)]

            while True:
                remaining = call.deadline - time.monotonic()
                found = ready(min(max(remaining, 0.0), POLL_PERIOD_S))
                if conn in found:
                    return
                if not self._still_runs():
                    # A forked descendant can hold the pipe open after a crash, so no end
                    # of the pipe follows the last reply.
                    if conn in ready(0):
                        return
                    raise self._stopped_early(call)
                if remaining <= 0:
                    raise self._kill_unresponsive(call)
                if found:
                    # The forkserver is gone. Only the process tells when the worker exits.
                    selector.unregister(self._exit_sentinel)

    def _still_runs(self) -> bool:
        """Whether the process that was started runs. Its PID can be another process by now."""
        pid = self.started_pid
        return is_pid_alive(pid) and process_identity(pid) == self._identity

    def _stopped_early(self, call: _Call) -> EOFError:
        # It exited, or it closed the pipe to stop its modules after a SIGTERM.
        return EOFError(
            f"Worker {self._worker_id} stopped before it answered {type(call.request).__name__}"
        )

    def _kill_unresponsive(self, call: _Call) -> TimeoutError:
        """Kill the worker, because its replies would be out of step from now on."""
        what = type(call.request).__name__
        module = self._instance_names.get(getattr(call.request, "module_id", -1))
        if module is not None:
            what += f" for {module}"
        self.kill_reason = f"no answer to {what} within {call.timeout:g} s"
        logger.error(
            WORKER_UNRESPONSIVE,
            worker_id=self._worker_id,
            pid=self.started_pid,
            request=what,
            timeout=call.timeout,
            modules=list(self._instance_names.values()),
        )
        # Not by the PID alone, which another process can have by now.
        if self._still_runs():
            with suppress(ProcessLookupError):
                os.kill(self.started_pid, signal.SIGKILL)
        # The caller finds the worker dead, so its next request does not go to it.
        wait([self._exit_sentinel], DEFAULT_THREAD_JOIN_TIMEOUT)
        return TimeoutError(
            f"Worker {self._worker_id} did not answer {what} "
            f"within {call.timeout:g} s and was killed"
        )

    def undeploy_module(self, module_id: int) -> None:
        """Stop and remove a single module from the worker process."""
        # Only a confirmed exit permits removal without a teardown reply.
        # The child may exit before or during this request.
        if not self.has_exited:
            try:
                response = self.send_request(
                    UndeployModuleRequest(module_id=module_id), WORKER_SHUTDOWN_TIMEOUT
                )
            except (BrokenPipeError, EOFError, ConnectionResetError):
                if not self.has_exited:
                    raise
            else:
                if response.error:
                    raise RuntimeError(f"Failed to undeploy module: {response.error}")

        self._modules.pop(module_id, None)
        # A worker that died keeps the name, for the report of its death.
        if not self.has_exited:
            self._instance_names.pop(module_id, None)

    def suppress_console(self) -> None:
        """Send what the worker prints to its file in the run folder."""
        self._console_off = True
        if self._conn is None:
            return
        try:
            response = self.send_request(SuppressConsoleRequest(), WORKER_REQUEST_TIMEOUT)
        except (BrokenPipeError, EOFError, ConnectionResetError, TimeoutError):
            # The watcher reports the death. Other workers still need to detach.
            logger.warning("Worker exited during console redirection", worker_id=self._worker_id)
            return
        if response.error:
            raise RuntimeError(f"Worker {self.worker_id} failed to detach output: {response.error}")

    def _request_shutdown(self, conn: Connection) -> None:
        _send(conn, ShutdownRequest(console_off=is_redirected()))
        if conn.poll(timeout=WORKER_RESPONSE_TIMEOUT):
            _recv(conn)
            return
        logger.warning(
            "Worker did not respond to shutdown, closing pipe.",
            timeout=WORKER_RESPONSE_TIMEOUT,
            worker_id=self._worker_id,
        )

    def _close_busy_pipe(self) -> None:
        with self._lock:
            if self._conn is not None:
                self._conn.close()
                self._conn = None

    def shutdown(self) -> None:
        # Before asking, so that nobody takes the exit for a death.
        self._stop_requested = True
        conn = self._conn
        if conn is not None:
            if self._lock.acquire(timeout=DEFAULT_THREAD_JOIN_TIMEOUT):
                try:
                    self._request_shutdown(conn)
                except (BrokenPipeError, EOFError, ConnectionResetError, BlockingIOError):
                    # A worker already stopping on SIGTERM closes its pipe before cleanup.
                    # A dead one can leave a full pipe that a child of it keeps open.
                    pass
                finally:
                    conn.close()
                    self._conn = None
                    self._lock.release()
            else:
                # A reader may still need the descriptor for the rest of a reply.
                # Let it finish while the process join bounds the shutdown wait.
                logger.warning("Worker pipe busy during shutdown", worker_id=self._worker_id)
                threading.Thread(target=self._close_busy_pipe, daemon=True).start()

        if self._process is not None:
            # A busy worker starts cleanup on pipe closure after its current call.
            timeout = WORKER_SHUTDOWN_TIMEOUT
            self._process.join(timeout=timeout)
            if self._process.is_alive():
                logger.warning(
                    "Worker still alive after shutdown timeout, terminating.",
                    timeout=timeout,
                    worker_id=self._worker_id,
                )
                self._process.terminate()
                self._process.join(timeout=1)
                if self._process.is_alive():
                    logger.warning(
                        "Worker ignored termination, killing.",
                        worker_id=self._worker_id,
                    )
                    self._process.kill()
                    self._process.join(timeout=1)
                    if self._process.is_alive():
                        raise RuntimeError(f"Worker {self._worker_id} did not exit after SIGKILL")
            self._process.close()
            self._process = None
            if self._console_off:
                limit_output_of_exited(_output_name(self._worker_id))
        self._modules.clear()
        self._instance_names.clear()
        self._reserved = 0


@dataclass
class _WorkerState:
    instances: dict[int, Any]
    worker_id: int
    should_stop: bool = False


def _output_name(worker_id: int) -> str:
    return f"worker-{worker_id}"


def _worker_entrypoint(conn: Connection, worker_id: int, console_off: bool) -> None:
    # The coordinator handles shutdown.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    # The coordinator blocks SIGHUP while it builds, and its children inherit that. A child
    # of this worker inherits an ignored signal instead, which it can still handle.
    signal.pthread_sigmask(signal.SIG_UNBLOCK, {signal.SIGHUP})
    if console_off:
        redirect_output(_output_name(worker_id))
    state = _WorkerState(instances={}, worker_id=worker_id)

    def stop_modules(signum: int, frame: object) -> None:
        logger.info(
            "Worker received signal, stopping its modules", signal=signum, worker_id=worker_id
        )
        state.should_stop = True

    # The watchdog and systemd end a worker with SIGTERM. Its modules are stopped first.
    signal.signal(signal.SIGTERM, stop_modules)

    try:
        _worker_loop(conn, state)
    except Exception as e:
        # `f"... {e}"` is often empty (some exceptions stringify to "")
        # and structlog's `exc_info` rendering may be elided in captured
        # CI logs. Always emit the full traceback to stderr so the cause
        # is visible regardless of the structured-log handler config.
        traceback.print_exception(e, file=sys.stderr)
        sys.stderr.flush()
        logger.error(
            "Worker process error",
            worker_id=worker_id,
            error_type=type(e).__name__,
            error_repr=repr(e),
            exc_info=True,
        )
    finally:
        conn.close()
        begin_shutdown()
        for module_id, instance in reversed(list(state.instances.items())):
            try:
                logger.info(
                    "Worker stopping module...",
                    module=type(instance).__name__,
                    worker_id=worker_id,
                    module_id=module_id,
                )
                instance.stop()
                logger.info(
                    "Worker module stopped.",
                    module=type(instance).__name__,
                    worker_id=worker_id,
                    module_id=module_id,
                )
            except Exception:
                logger.error("Error during worker shutdown", exc_info=True)
        try:
            # Disconnect provider singletons so broker sessions close promptly.
            shutdown_all_providers()
        except Exception:
            logger.error("Error during worker provider shutdown", exc_info=True)
        # Forkserver workers can exit without running atexit handlers.
        close_output()


def _start_warm_up(instance: ModuleBase) -> None:
    """Pay the module's first-use imports on a daemon thread, overlapping the
    other workers' deploys and the wiring phase instead of landing in start().

    Subscribing calls ``<type>.lcm_warmup()`` (open3d, 2.5 s for PointCloud2)
    and McpServer's first ``get_skills()`` imports langchain_core.tools. Either
    one, if it arrives while this thread is still importing, just waits on the
    module import lock.
    """
    types: set[type] = set()
    if instance.warm_up_inputs:
        # Collected here, not on the thread: wiring RPCs add attributes to the
        # instance, and these properties iterate its __dict__.
        types = {stream.type for stream in [*instance.inputs.values(), *instance.ios.values()]}

    def warm_up() -> None:
        for msg_type in types:
            warmup = getattr(msg_type, "lcm_warmup", None)
            if warmup is None:
                continue
            try:
                warmup()
            except Exception:
                logger.warning("Stream type warm-up failed", type=msg_type, exc_info=True)
        try:
            instance.get_skills()
        except ImportError:
            pass  # no agent stack installed, so nothing will ask for skills
        except Exception:
            logger.warning("Skill warm-up failed", module=type(instance).__name__, exc_info=True)

    threading.Thread(target=warm_up, name=f"warmup-{type(instance).__name__}", daemon=True).start()


def _handle_request(request: Any, state: _WorkerState) -> WorkerResponse:
    match request:
        case DeployModuleRequest(module_id=module_id, module_class=module_class, kwargs=kwargs):
            host_config = kwargs.get("g")
            if host_config is not None:
                global_config.update(**host_config.model_dump())

            instance = module_class(**kwargs)
            state.instances[module_id] = instance
            _start_warm_up(instance)

            return WorkerResponse(result=module_id)

        case SetRefRequest(module_id=module_id, ref=ref):
            state.instances[module_id].ref = ref
            return WorkerResponse(result=state.worker_id)

        case GetAttrRequest(module_id=module_id, name=name):
            return WorkerResponse(result=getattr(state.instances[module_id], name))

        case CallMethodRequest(module_id=module_id, name=name, args=args, kwargs=kwargs):
            method = getattr(state.instances[module_id], name)
            return WorkerResponse(result=method(*args, **kwargs))

        case UndeployModuleRequest(module_id=module_id):
            stopping_instance = state.instances.get(module_id)
            if stopping_instance is not None:
                stopping_instance.stop()
                del state.instances[module_id]
            return WorkerResponse(result=True)

        case SuppressConsoleRequest():
            redirect_output(_output_name(state.worker_id))
            return WorkerResponse(result=True)

        case ShutdownRequest(console_off=console_off):
            state.should_stop = True
            if console_off:
                redirect_output(_output_name(state.worker_id), or_devnull=True)
            return WorkerResponse(result=True)

        case _:
            return WorkerResponse(error=f"Unknown request type: {type(request)}")


def _worker_loop(conn: Connection, state: _WorkerState) -> None:
    while not state.should_stop:
        try:
            if not conn.poll(timeout=0.1):
                continue
            payload = conn.recv_bytes()
        except EOFError:
            break

        request: Any = None
        try:
            request = decode(payload)
            response = _handle_request(request, state)
        except Exception as e:
            response = WorkerResponse(
                error=f"{e.__class__.__name__}: {e}\n{traceback.format_exc()}"
            )

        try:
            _send(conn, response)
        except (BrokenPipeError, EOFError):
            break
        except Exception as e:
            # A result that cannot be encoded must not take the worker with it.
            logger.error(
                "Worker response could not be sent",
                worker_id=state.worker_id,
                request=type(request).__name__,
                name=getattr(request, "name", None),
                error_repr=repr(e),
            )
            try:
                _send(conn, WorkerResponse(error=f"{e.__class__.__name__}: {e}"))
            except (BrokenPipeError, EOFError):
                break
