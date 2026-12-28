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

from collections.abc import Callable
from http import HTTPStatus
import importlib
import inspect
import threading
import typing
from typing import Any

from fastapi.encoders import jsonable_encoder
import psutil

from dimos.core.run_registry import RunEntry
from dimos.protocol.encode import cbor
from dimos.protocol.rpc.rpc_utils import RemoteError, SerializedException, serialize_exception
from experimental.gateway.errors import ApiError

# ModuleConfig fields the coordinator sets for its own wiring, not for editing
INFRASTRUCTURE_FIELDS = frozenset({"rpc_transport", "g", "instance_name", "rpc_name"})


class RpcRaisedError(Exception):
    """The called RPC raised `error`."""

    def __init__(self, error: Exception) -> None:
        super().__init__(error)
        self.error = error


def raised_exception(error: Exception) -> SerializedException:
    """`error` as dimos's RPC exception reply carries it, with the module's own type and traceback when it has them."""
    serialized = serialize_exception(error)
    remote = error if isinstance(error, RemoteError) else error.__cause__
    if isinstance(remote, RemoteError):
        type_module, _, type_name = remote.remote_type.rpartition(".")
        serialized["type_name"], serialized["type_module"] = type_name, type_module
        serialized["traceback"] = remote.remote_traceback
    return serialized


class NothingRunningError(ApiError):
    def __init__(self) -> None:
        super().__init__(409, "nothing running")


def instance_id(remote_name: str) -> str:
    """The id rebuilt from an instance's name, for a coordinator too old to report its key: `robot0:go2connection`."""
    # a namespaced instance's name is its key; an un-namespaced one's is its class name (key = lowercase class)
    return remote_name.replace("/", ":") if "/" in remote_name else remote_name.lower()


def module_id_of(instance: Any) -> str:
    """The coordinator's key for an instance, `/` written as `:` so it is one path segment: `robot0:go2connection`."""
    if instance.key:
        return str(instance.key).replace("/", ":")
    return instance_id(instance.instance_name)


def flag_value(argv: list[str], flag: str) -> str | None:
    """The last `--flag=value` or `--flag value` in a command line."""
    found = None
    for index, arg in enumerate(argv):
        if arg.startswith(flag + "="):
            found = arg.partition("=")[2]
        elif arg == flag and index + 1 < len(argv):
            found = argv[index + 1]
    return found


def run_transport(entry: RunEntry) -> str | None:
    """The transport a run said it uses: its registry entry's global overrides, its command line, or its env."""
    from experimental.gateway.launches import current_launch

    if transport := entry.config_overrides.get("transport"):
        return str(transport)
    if transport := flag_value(list(entry.original_argv), "--transport"):
        return transport
    launch = current_launch() or {}
    if int(launch.get("pid") or -1) == entry.pid:
        if transport := launch.get("config", {}).get("global", {}).get("transport"):
            return str(transport)
    try:
        environment: dict[str, str] = psutil.Process(entry.pid).environ()
    except psutil.Error:
        environment = {}
    return environment.get("DIMOS_TRANSPORT")


def _last_flag_value(argv: list[str], flags: tuple[str, ...]) -> str | None:
    """The last `--flag=value` or `--flag value` for any flag in *flags*."""
    found = None
    for index, arg in enumerate(argv):
        for flag in flags:
            if arg.startswith(flag + "="):
                found = arg.partition("=")[2]
                break
            if arg == flag and index + 1 < len(argv):
                found = argv[index + 1]
                break
    return found


def run_domain_id(entry: RunEntry) -> str | None:
    """The domain ID a run uses: its registry entry, overrides, CLI flags, launch, env, or cwd."""
    from dimos.core.domain_id import default_domain_id
    from experimental.gateway.launches import current_launch

    if entry.domain_id is not None:
        return str(entry.domain_id)
    for key in ("domain_id", "zenoh_domain"):
        if key in entry.config_overrides and entry.config_overrides[key] is not None:
            return str(entry.config_overrides[key])
    domain = _last_flag_value(list(entry.original_argv), ("--domain-id", "--zenoh-domain"))
    if domain is not None:
        return domain
    launch = current_launch() or {}
    if int(launch.get("pid") or -1) == entry.pid:
        launch_global = launch.get("config", {}).get("global", {})
        for key in ("domain_id", "zenoh_domain"):
            if key in launch_global and launch_global[key] is not None:
                return str(launch_global[key])
    try:
        process = psutil.Process(entry.pid)
        environment: dict[str, str] = process.environ()
        for env_key in ("DIMOS_DOMAIN_ID", "DOMAIN_ID", "ZENOH_DOMAIN"):
            if env_key in environment:
                return environment[env_key]
        cwd = entry.cwd or process.cwd()
        return default_domain_id(cwd)
    except psutil.Error:
        if entry.cwd:
            return default_domain_id(entry.cwd)
        return None


def connect_dimos() -> Any:
    """`Dimos.connect()` on the transport and domain the active run uses, since connect finds the
    coordinator on the gateway's own GlobalConfig."""
    from dimos.core.global_config import GlobalConfig, global_config
    from dimos.core.run_registry import get_most_recent
    from dimos.porcelain.dimos import Dimos

    entry = get_most_recent(alive_only=True)
    transport = run_transport(entry) if entry is not None else None
    domain_id = run_domain_id(entry) if entry is not None else None
    # TODO(core): Dimos.connect could take transport/domain_id instead of reading the process-wide GlobalConfig
    global_config.update(
        transport=transport or GlobalConfig().transport,
        domain_id=domain_id if domain_id is not None else GlobalConfig().domain_id,
    )
    return Dimos.connect()


def config_fields(class_path: str) -> dict[str, Any]:
    """The pydantic fields of a module class's config, by name (none when the class can't be loaded)."""
    try:
        module, name = class_path.rsplit(".", 1)
        config_cls = typing.get_type_hints(getattr(importlib.import_module(module), name))["config"]
        return dict(config_cls.model_fields)
    except Exception:  # the class is the module's own code
        return {}


def live_run_id() -> str | None:
    from dimos.core.run_registry import get_most_recent

    entry = get_most_recent(alive_only=True)
    return None if entry is None else str(entry.run_id)


class Live:
    """The running blueprint through one kept-open `Dimos.connect()`, reconnected when the run changes. Its RPCs are
    called directly (no MCP, so no capability holds): this API is for buttons, agents use the python API."""

    def __init__(
        self,
        connect: Callable[[], Any] = connect_dimos,
        run_id: Callable[[], str | None] = live_run_id,
    ) -> None:
        self._connect, self._run_id = connect, run_id
        self._app: Any = None
        self._connected_to: str | None = None
        self._lock = threading.Lock()
        # the RPCs an instance described itself, by instance name, for the run that is connected
        self._signatures: dict[str, list[Any]] = {}
        # streams with a peek in flight: a repeat peek is dropped instead of taking another worker thread
        self._peeking: set[tuple[str | None, str]] = set()
        self._peeking_lock = threading.Lock()

    def app(self) -> Any:
        return self._connection()[0]

    def _connection(self) -> tuple[Any, dict[str, list[Any]]]:
        with self._lock:
            run = self._run_id()
            if self._app is not None and run != self._connected_to:
                self._app.stop()
                self._app = None
                self._signatures = {}
            if run is None:
                raise NothingRunningError()
            if self._app is None:
                try:
                    self._app = self._connect()
                except (RuntimeError, TimeoutError):
                    raise NothingRunningError() from None
                self._connected_to = run
            return self._app, self._signatures

    def _rpcs(self, instance: Any, app: Any, cache: dict[str, list[Any]]) -> list[Any]:
        """The instance's RPCs with their parameters. `list_modules` reads them from the class, and has only the names
        of a class this environment can't import (a module of a package the gateway runs without): the instance
        describes those itself."""
        name = instance.instance_name
        with self._lock:
            if name in cache:
                return cache[name]
        if "get_rpc_signatures" not in {rpc.name for rpc in instance.rpcs}:
            return list(instance.rpcs)  # its dimos is older than that RPC
        try:
            module, _ = instance.qualified_path.rsplit(".", 1)
            importlib.import_module(module)
            return list(instance.rpcs)
        except ImportError:
            pass
        try:
            signatures: list[Any] = app.get_module(name).get_rpc_signatures()
        except TimeoutError:
            return list(instance.rpcs)
        with self._lock:
            if cache is self._signatures:
                cache[name] = signatures
        return signatures

    def modules(self, scanned: dict[str, Any] | None) -> list[dict[str, Any]]:
        """Each instance with its RPCs (doc, params and skill flag as the last scan found them, else params from the instance itself) and streams."""
        from experimental.gateway.introspect import base_rpcs, choices

        app, cache = self._connection()
        by_class = {
            module["class"]: module for module in (scanned or {}).get("modules", {}).values()
        }
        instances = app.list_modules()
        streams = self.streams(instances)
        found = []
        for instance in instances:
            module_id = module_id_of(instance)
            known = {
                rpc["name"]: rpc
                for rpc in by_class.get(instance.qualified_path, {}).get("rpcs", [])
            }
            rpcs = [
                {
                    **known.get(
                        rpc.name,
                        {
                            # the scan never saw this class, so the running instance's signature
                            "params": [
                                {
                                    "name": param.name,
                                    "type": param.type_name,
                                    "default": param.default,
                                    "required": param.default is None
                                    and param.kind not in ("VAR_POSITIONAL", "VAR_KEYWORD"),
                                    "choices": choices(param.annotation),
                                }
                                for param in rpc.params
                            ],
                            "return_type": rpc.return_type,
                            "skill": None,
                        },
                    ),
                    "name": rpc.name,
                    "module": module_id,
                    "doc": known.get(rpc.name, {}).get("doc") or rpc.documentation or "",
                }
                for rpc in sorted(self._rpcs(instance, app, cache), key=lambda rpc: rpc.name)
                if rpc.name in known or rpc.name not in base_rpcs()
            ]
            found.append(
                {
                    "id": module_id,
                    "class": instance.class_name,
                    "catalogId": instance.qualified_path,
                    "namespace": module_id.rsplit(":", 1)[0] if ":" in module_id else None,
                    "doc": instance.documentation or "",
                    "rpcs": rpcs,
                    "streams": [stream for stream in streams if stream["module"] == module_id],
                }
            )
        return sorted(found, key=lambda module: module["id"])

    def module(self, scanned: dict[str, Any] | None, module_id: str) -> dict[str, Any]:
        modules = self.modules(scanned)
        found = next((listed for listed in modules if listed["id"] == module_id), None)
        if found is None:
            running = ", ".join(listed["id"] for listed in modules) or "none"
            raise ApiError(404, f"no running module {module_id} (running: {running})")
        return found

    def streams(self, instances: list[Any] | None = None) -> list[dict[str, Any]]:
        app = self.app()
        # A stream names its module as listed; the listing gives that name's id.
        ids = {
            instance.instance_name: module_id_of(instance)
            for instance in (app.list_modules() if instances is None else instances)
        }
        return [
            {
                "name": stream.name,
                "type": stream.type_name,
                "direction": stream.direction,
                "channel": stream.channel,
                "module": ids.get(stream.module_name, instance_id(str(stream.module_name or ""))),
            }
            for stream in app.list_streams()
        ]

    def call(
        self,
        scanned: dict[str, Any] | None,
        module_id: str,
        name: str,
        args: list[Any],
        kwargs: dict[str, Any],
        timeout: float | None = None,
    ) -> dict[str, Any]:
        try:
            result = self.invoke(scanned, module_id, name, args, kwargs, timeout)
        except RpcRaisedError as raised:
            error = raised.error
            return {"ok": False, "result": None, "error": f"{type(error).__name__}: {error}"}
        try:
            encoded = jsonable_encoder(result)
        except ValueError:  # jsonable_encoder's error for a value with no fields it can read (no __dict__, not iterable)
            encoded = str(result)
        return {"ok": True, "result": encoded, "error": None}

    def call_cbor(
        self, scanned: dict[str, Any] | None, module_id: str, name: str, body: bytes
    ) -> bytes:
        """`call` in dimos's CBOR: `{args, kwargs, timeout}` in, `{result, error}` out, messages as their LCM bytes."""
        try:
            request = cbor.decode(body) if body else {}
        except cbor.CborDecodeError as error:
            raise ApiError(HTTPStatus.BAD_REQUEST, f"the body isn't dimos CBOR: {error}")
        if not isinstance(request, dict) or not set(request) <= {"args", "kwargs", "timeout"}:
            raise ApiError(HTTPStatus.BAD_REQUEST, "the body is a map of args, kwargs and timeout")
        args, kwargs, timeout = (
            request.get("args", []),
            request.get("kwargs", {}),
            request.get("timeout"),
        )
        if not isinstance(args, list | tuple) or not isinstance(kwargs, dict):
            raise ApiError(HTTPStatus.BAD_REQUEST, "args is an array and kwargs a map")
        try:
            result = self.invoke(scanned, module_id, name, list(args), kwargs, timeout)
        except RpcRaisedError as raised:
            return cbor.encode({"result": None, "error": raised_exception(raised.error)})
        try:
            return cbor.encode({"result": result, "error": None})
        except TypeError as error:
            return cbor.encode({"result": None, "error": raised_exception(error)})

    def invoke(
        self,
        scanned: dict[str, Any] | None,
        module_id: str,
        name: str,
        args: list[Any],
        kwargs: dict[str, Any],
        timeout: float | None,
    ) -> Any:
        """What the instance's RPC returns; RpcRaisedError (the exception as its cause) when the method raised."""
        module = self.module(scanned, module_id)
        # every RPC the instance has, including the base-class ones (get_config, ...) that modules() leaves out of its list
        callable_rpcs = sorted(
            rpc.name
            for instance in self.app().list_modules()
            if module_id_of(instance) == module_id
            for rpc in instance.rpcs
        )
        if name not in callable_rpcs:
            listed = ", ".join(callable_rpcs)
            raise ApiError(404, f"{module_id} has no RPC {name} (its RPCs: {listed})")
        handle = self._handle(module_id, module)
        try:
            return getattr(handle, name).call_with_timeout(timeout, *args, **kwargs)
        except TimeoutError:
            raise ApiError(500, f"{module_id}/{name} didn't answer in time")
        except Exception as error:
            raise RpcRaisedError(error) from error

    def _handle(self, module_id: str, module: dict[str, Any]) -> Any:
        # The id is the module's key; a coordinator too old to report keys is reached by the class instead.
        try:
            return self.app().get_module(module_id.replace(":", "/"))
        except KeyError:
            return self.app().get_module(module["class"])

    def config(self, module_id: str) -> dict[str, Any]:
        """The instance's config fields (its `get_config` RPC); a secret, or a field JSON can't carry, is readonly."""
        from experimental.gateway.introspect import (
            field_schema,
            is_secret_name,
            secret_annotation,
            secret_value,
        )
        from experimental.gateway.launches import HIDDEN

        module = self.module(None, module_id)
        instance = next(
            found for found in self.app().list_modules() if module_id_of(found) == module_id
        )
        if "get_config" not in {rpc.name for rpc in instance.rpcs}:
            raise ApiError(
                404, f"{module_id} has no get_config RPC (its dimos is older than the gateway)"
            )
        try:
            result = self._handle(module_id, module).get_config()
        except TimeoutError:
            raise ApiError(500, f"{module_id}/get_config didn't answer in time")
        fields = config_fields(module["catalogId"])
        config: dict[str, Any] = {}
        readonly: list[str] = []
        for field, value in dict(result).items():
            if field in INFRASTRUCTURE_FIELDS:
                continue
            kind = fields[field].annotation if field in fields else None
            # by the value too: the class of a module of another package is not in the gateway's environment
            if is_secret_name(field) or secret_annotation(kind) or secret_value(value):
                config[field] = HIDDEN
                readonly.append(field)
                continue
            try:
                config[field] = jsonable_encoder(value)
            except ValueError:  # jsonable_encoder's error for a value with no fields it can read
                config[field] = str(value)
                readonly.append(field)
                continue
            # get_config sends what JSON can't carry as its repr: the field's type says which those are
            if field in fields and field_schema(kind) is None:
                readonly.append(field)
        return {"config": config, "readonly": readonly}

    def module_ids(self) -> set[str]:
        """The running blueprint's instance ids (empty when nothing runs)."""
        try:
            app = self.app()
        except NothingRunningError:
            return set()
        return {module_id_of(instance) for instance in app.list_modules()}

    def restart(
        self, module_id: str, config: dict[str, Any] | None = None, reload_source: bool = True
    ) -> dict[str, Any]:
        """Restart that one instance (a namespaced robot's, not every copy of its class), with `config` (field ->
        value) merged over its config first, so a changed setting takes effect."""
        self.module(None, module_id)
        try:
            self.app().restart_instance(
                module_id.replace(":", "/"), reload_source=reload_source, config=config
            )
        except Exception as error:
            return {"ok": False, "error": f"{type(error).__name__}: {error}"}
        finally:
            with self._lock:
                self._signatures = {}
        return {"ok": True, "error": None}

    def unload(self, module_id: str) -> dict[str, Any]:
        """Stop and remove that one instance (a namespaced robot's, not every copy of its class)."""
        self.module(None, module_id)
        try:
            self.app().unload_instance(module_id.replace(":", "/"))
        except Exception as error:
            return {"ok": False, "error": f"{type(error).__name__}: {error}"}
        finally:
            with self._lock:
                self._signatures = {}
        return {"ok": True, "error": None}

    def peek(
        self, name: str, timeout: float | None = None, module_id: str | None = None
    ) -> dict[str, Any]:
        """The next message on `module_id`'s stream `name`, or with no `module_id` on the first module that has one."""
        key = (module_id, name)
        with self._peeking_lock:
            if key in self._peeking:
                where = f"{module_id}/{name}" if module_id else name
                raise ApiError(HTTPStatus.CONFLICT, f"busy: {where} is already being peeked")
            self._peeking.add(key)
        try:
            return self._peek(name, timeout, module_id)
        finally:
            with self._peeking_lock:
                self._peeking.discard(key)

    def _peek(self, name: str, timeout: float | None, module_id: str | None) -> dict[str, Any]:
        from dimos.core.module import PeekNotFound
        from dimos.porcelain.dimos import Dimos

        if timeout is None:
            timeout = inspect.signature(Dimos.peek_stream).parameters["timeout"].default
        # Without a module, only the stream's name matters, so the module listing isn't asked for.
        stream = (
            next(
                (
                    {"type": listed.type_name}
                    for listed in self.app().list_streams()
                    if listed.name == name
                ),
                None,
            )
            if module_id is None
            else next(
                (
                    listed
                    for listed in self.streams()
                    if listed["name"] == name and listed["module"] == module_id
                ),
                None,
            )
        )
        if stream is None:
            raise ApiError(
                HTTPStatus.NOT_FOUND,
                f"no running stream {name}" + (f" on {module_id}" if module_id else ""),
            )
        if module_id is None:
            try:
                value = self.app().peek_stream(name, timeout)
            except LookupError as error:
                raise ApiError(HTTPStatus.NOT_FOUND, str(error))
        else:
            try:
                value = self._handle(module_id, self.module(None, module_id)).peek_stream(
                    name, timeout
                )
            except TimeoutError:
                raise ApiError(
                    HTTPStatus.INTERNAL_SERVER_ERROR,
                    f"{module_id}/peek_stream didn't answer in time",
                )
            if isinstance(value, PeekNotFound):
                raise ApiError(HTTPStatus.NOT_FOUND, f"{module_id} has no stream {name}")
        if value is None:
            raise ApiError(HTTPStatus.GATEWAY_TIMEOUT, f"{name} sent nothing within {timeout} s")
        try:
            encoded = jsonable_encoder(value)
        except ValueError:  # jsonable_encoder's error for a value with no fields it can read (no __dict__, not iterable)
            encoded = str(value)
        return {
            "name": name,
            "type": stream["type"],
            "value": encoded,
            "ts": getattr(value, "ts", None),
        }
