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

"""A Python native module's process side (like the Rust SDK); python 3.9 with only zenoh and cbor2, no dimos imports."""

from __future__ import annotations

from collections.abc import Callable
import json
import logging
import queue
import signal
import sys
import threading
import traceback
from typing import Any, TypeVar

import cbor2
import zenoh

F = TypeVar("F", bound=Callable[..., Any])

logger = logging.getLogger(__name__)

# Mirrors _ZENOH_KEYS in dimos/protocol/service/zenohservice.py.
_ZENOH_KEYS = {
    "mode": "mode",
    "connect": "connect/endpoints",
    "listen": "listen/endpoints",
    "multicast": "scouting/multicast/enabled",
    "scout_addr": "scouting/multicast/address",
    "interface": "scouting/multicast/interface",
    "gossip": "scouting/gossip/enabled",
    "connect_timeout_ms": "connect/timeout_ms",
    "shm": "transport/shared_memory/enabled",
}
# Empty means zenoh's own default.
_ZENOH_DEFAULTED_WHEN_EMPTY = ("connect", "listen", "scout_addr", "connect_timeout_ms")


def rpc(fn: F) -> F:
    """An rpc this process serves; the wrapper forwards calls to it."""
    vars(fn)["__rpc__"] = True
    return fn


def rpc_names(process_class: type) -> list[str]:
    """The ``@rpc`` methods of a process class, apart from its start and stop."""
    return sorted(
        name
        for name in dir(process_class)
        if name not in ("start", "stop")
        and not name.startswith("_")  # a module's rpcs never include these
        and getattr(getattr(process_class, name, None), "__rpc__", False)
    )


def zenoh_session(session: dict[str, Any]) -> Any:
    """Open a zenoh session on the settings the wrapper sent."""
    if not session.get("mode"):
        # {} is an LCM-transport launch; fail loudly rather than publish into the void.
        logger.error("no zenoh session on stdin; python native modules are zenoh-only")
        sys.exit(2)
    cfg = zenoh.Config()
    for name, value in session.items():
        key = _ZENOH_KEYS.get(name)
        if key is None or (not value and name in _ZENOH_DEFAULTED_WHEN_EMPTY):
            continue
        cfg.insert_json5(key, json.dumps(value))
    return zenoh.open(cfg)


def publish_once_heard(z: Any, key: str, payload: bytes) -> None:
    """Put once a subscriber is routed: a put made before zenoh routes it is dropped."""
    publisher = z.declare_publisher(key.lstrip("/"))
    heard = threading.Event()
    listener = publisher.declare_matching_listener(
        lambda status: heard.set() if status.matching else None
    )
    if publisher.matching_status.matching:
        heard.set()
    heard.wait()
    publisher.put(payload)
    listener.undeclare()
    publisher.undeclare()


class NativeProcess:
    """Start/stop hooks and @rpc methods, run one call at a time on the main thread, rpcs only after start."""

    def __init__(self, launch: dict[str, Any]) -> None:
        self.launch = launch
        self.topics: dict[str, str] = launch["topics"]
        self.config: dict[str, Any] = launch.get("config") or {}
        self.session = zenoh_session(launch.get("session") or {})
        # The tag dimos wraps every tuple in, sent by the wrapper since this file can't import dimos.
        self._tuple_tag: int = launch["python"]["tuple_tag"]
        # Every call, and any failure a worker thread reports, reaches the main thread here.
        self._calls: queue.Queue[tuple[str, Any]] = queue.Queue()

    def start(self) -> None:
        """Runs on the module's start rpc, or at once when launched without a wrapper."""

    def stop(self) -> None:
        """Runs on the module's stop rpc, or on SIGTERM without a wrapper; the process exits after it."""

    def fail(self, error: BaseException) -> None:
        """End the process with this error, from any thread, so the wrapper sees it die."""
        self._calls.put(("", error))

    @classmethod
    def main(cls) -> None:
        """Read the launch line from stdin, then serve until stopped."""
        process = cls(json.loads(sys.stdin.readline()))
        try:
            process.serve()
        finally:
            process.session.close()

    def serve(self) -> None:
        section = self.launch.get("rpc") or {}
        if "start" not in section:
            self._serve_without_a_wrapper()
            return
        # Only the calls the wrapper forwards: a method the wrapper overrides stays unserved.
        own_rpcs = set(rpc_names(type(self)))
        served = sorted(name for name in section.get("calls", {}) if name in own_rpcs)
        addresses = {
            "start": section["start"],
            "stop": section["stop"],
            **{name: section["calls"][name] for name in served},
        }
        queryables = [
            self.session.declare_queryable(
                address["key"],
                lambda query, name=name: self._calls.put((name, query)),
                complete=True,
            )
            for name, address in addresses.items()
        ]
        self._error_encoding = section["start"]["error_encoding"]
        register = section["register"]
        registration = {"kind": register["kind"], "name": register["name"], "rpcs": served}
        publish_once_heard(self.session, register["channel"], cbor2.dumps(registration))

        started = False
        waiting: list[tuple[str, Any]] = []
        try:
            while True:
                name, query = self._next_call()
                if name == "stop":
                    self._answer(query, self.stop if started else lambda: None)
                    return
                if name == "start" and started:
                    # A repeated start is answered and does nothing.
                    self._answer(query, lambda: None)
                elif name == "start":
                    started = self._answer(query, self.start)
                    for held_name, held_query in waiting if started else []:
                        self._answer(held_query, getattr(self, held_name))
                    waiting = [] if started else waiting
                elif started:
                    self._answer(query, getattr(self, name))
                else:
                    waiting.append((name, query))
        finally:
            for queryable in queryables:
                queryable.undeclare()

    def _serve_without_a_wrapper(self) -> None:
        signal.signal(signal.SIGTERM, lambda *_: self._calls.put(("stop", None)))
        signal.signal(signal.SIGINT, lambda *_: self._calls.put(("stop", None)))
        self.start()
        self._next_call()
        self.stop()

    def _next_call(self) -> tuple[str, Any]:
        name, query = self._calls.get()
        if name == "":
            raise query
        return name, query

    def _answer(self, query: Any, method: Callable[..., Any]) -> bool:
        """Run one call and reply with its result or its error; True when it returned."""
        # python's call_nowait marks its query with an attachment and wants no reply.
        nowait = query.attachment is not None
        try:
            payload = query.payload
            args, kwargs = ((), {})
            if payload is not None:
                args, kwargs = cbor2.loads(payload.to_bytes(), tag_hook=self._untag)
            result = method(*args, **kwargs)
            if not nowait:
                query.reply(query.key_expr, cbor2.dumps(result))
            return True
        except Exception as error:
            logger.exception("rpc failed")
            if not nowait:
                query.reply_err(self._encode_error(error), encoding=self._error_encoding)
            return False
        finally:
            query.drop()

    def _untag(self, *args: Any) -> Any:
        # cbor2 5 calls tag_hook(decoder, tag), cbor2 6 calls tag_hook(tag, immutable).
        tag = next(a for a in args if isinstance(a, cbor2.CBORTag))
        if tag.tag == self._tuple_tag:
            return tuple(tag.value)
        raise TypeError(f"argument holds a python-only type (CBOR tag {tag.tag})")

    @staticmethod
    def _encode_error(error: Exception) -> bytes:
        exception = {
            "type_name": type(error).__name__,
            "type_module": type(error).__module__,
            "args": list(error.args),
            "traceback": traceback.format_exc(),
        }
        try:
            return cbor2.dumps(exception)
        except Exception:
            return cbor2.dumps({**exception, "args": [str(error)]})
