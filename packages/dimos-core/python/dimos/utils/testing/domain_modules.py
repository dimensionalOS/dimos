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

"""Modules shared by the domain isolation tests and their subprocesses."""

from __future__ import annotations

from collections.abc import Callable
import os
import threading
from typing import Any

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.native_module import LogFormat, NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.std_msgs.String import String


class _TalkerConfig(ModuleConfig):
    label: str = "a"


class _Talker(Module):
    config: _TalkerConfig
    chatter: Out[String]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(0.05):
            self.chatter.publish(String(self.config.label))

    @rpc
    def worker_pid(self) -> int:
        return os.getpid()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        super().stop()


class _Listener(Module):
    chatter: In[String]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._lock = threading.Lock()
        self._messages: list[str] = []
        self._unsub: Callable[[], None] | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._unsub = self.chatter.subscribe(self._on_msg)

    def _on_msg(self, msg: String) -> None:
        with self._lock:
            self._messages.append(msg.data)

    @rpc
    def received(self) -> list[str]:
        with self._lock:
            return list(self._messages)

    @rpc
    def worker_pid(self) -> int:
        return os.getpid()

    @rpc
    def stop(self) -> None:
        if self._unsub is not None:
            self._unsub()
            self._unsub = None
        super().stop()


class _ProbeNativeConfig(NativeModuleConfig):
    executable: str = ""
    output_file: str = ""
    log_format: LogFormat = LogFormat.TEXT


class _ProbeNative(NativeModule):
    config: _ProbeNativeConfig
    chatter: In[String]


_pinned_empty_domain_bp = autoconnect(
    _Talker.blueprint(label="from-pinned"),
    _Listener.blueprint(),
).global_config(domain_id="", n_workers=1, viewer="none")
