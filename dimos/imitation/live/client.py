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

"""Thread-safe TCP client for talking to :class:`LiveLearnerServer`."""

from __future__ import annotations

import ipaddress
import os
from pathlib import Path
import socket
import ssl
import stat
import tempfile
import threading
from typing import Any
import uuid

import numpy as np
from numpy.typing import NDArray

from dimos.inference.chunking import SmoothingKind
import dimos.inference.wire as live_wire
from dimos.inference.wire import (
    MAX_ARRAY_BYTES,
    measure_wire_rtt_ms,
    recv_frame,
    send_frame,
)


def _is_loopback_host(host: str) -> bool:
    if host.strip().lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(host.strip()).is_loopback
    except ValueError:
        return False


def local_token_path(port: int) -> Path:
    """Return the per-user loopback auth token file path for ``port``."""
    xdg_runtime = os.environ.get("XDG_RUNTIME_DIR")
    if xdg_runtime:
        xdg_path = Path(xdg_runtime)
        if xdg_path.is_dir():
            return xdg_path / "dimos" / f"live_learner_{port}.token"
    return Path.home() / ".cache" / "dimos" / f"live_learner_{port}.token"


def write_local_token(port: int, token: str) -> Path:
    """Atomically write ``token`` for ``port`` with ``0o600`` permissions."""
    token_path = local_token_path(port)
    token_path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    try:
        os.chmod(token_path.parent, 0o700)
    except OSError:
        pass
    tmp_fd, tmp_name = tempfile.mkstemp(
        dir=str(token_path.parent),
        prefix=f".{token_path.name}.",
        suffix=".tmp",
    )
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(tmp_fd, "w", encoding="utf-8") as handle:
            handle.write(f"{token}\n")
        os.chmod(tmp_path, 0o600)
        os.replace(tmp_path, token_path)
    except BaseException:
        tmp_path.unlink(missing_ok=True)
        raise
    return token_path


def read_local_token(port: int) -> str:
    """Read the per-user loopback auth token for ``port`` if owned by the current user."""
    token_path = local_token_path(port)
    try:
        file_stat = token_path.lstat()
    except OSError:
        return ""
    if not stat.S_ISREG(file_stat.st_mode):
        return ""
    getuid = getattr(os, "getuid", None)
    if callable(getuid) and file_stat.st_uid != getuid():
        return ""
    try:
        return token_path.read_text(encoding="utf-8").strip()
    except OSError:
        return ""


class _LearnerClient:
    """Thread-safe TCP client talking to :class:`LiveLearnerServer`."""

    def __init__(
        self,
        address: str,
        token: str,
        hello: dict[str, Any],
        *,
        tls: bool = False,
        tls_ca: str | None = None,
        allow_insecure_remote: bool = False,
    ) -> None:
        host, port_s = address.rsplit(":", 1)
        self._host = host
        self._port = int(port_s)
        self._token = token
        self._hello = hello
        self._tls = bool(tls or tls_ca is not None)
        self._tls_ca = tls_ca
        self._allow_insecure_remote = bool(allow_insecure_remote)
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self.wire_rtt_ms: float | None = None
        self.info: dict[str, Any] = {
            "ready": False,
            "episodes": 0,
            "autonorm": 10,
            "status": {},
        }

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self, timeout_s: float = 2.0) -> dict[str, Any]:
        with self._lock:
            is_loopback = _is_loopback_host(self._host)
            effective_token = self._token
            if not effective_token and is_loopback:
                effective_token = read_local_token(self._port)
            if not is_loopback and not effective_token:
                raise ValueError(
                    "Refusing unauthenticated remote TCP learner connection; set LI_TOKEN"
                )
            if not self._tls and not is_loopback and not self._allow_insecure_remote:
                raise ValueError(
                    "Refusing unencrypted remote TCP learner connection; use an SSH tunnel "
                    "to 127.0.0.1, enable tls=True, or set allow_insecure_remote=True on a "
                    "trusted private LAN"
                )
            self._close_unlocked()
            sock: socket.socket = socket.create_connection(
                (self._host, self._port), timeout=timeout_s
            )
            try:
                sock.settimeout(5.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if self._tls:
                    ctx = ssl.create_default_context(
                        cafile=str(Path(self._tls_ca).expanduser()) if self._tls_ca else None
                    )
                    ctx.minimum_version = ssl.TLSVersion.TLSv1_2
                    sock = ctx.wrap_socket(sock, server_hostname=self._host)
                send_frame(sock, {"op": "hello", "token": effective_token, **self._hello})
                reply, _ = recv_frame(sock)
                if "error" in reply:
                    raise RuntimeError(str(reply["error"]))
                shape = self._hello.get("image_shape", [128, 128, 3])
                payload_bytes = int(shape[0]) * int(shape[1]) * int(shape[2])
                rtt_ms = measure_wire_rtt_ms(sock, payload_bytes=payload_bytes, samples=3)
            except Exception:
                sock.close()
                self.wire_rtt_ms = None
                raise
            self._sock = sock
            self.info = reply
            self.wire_rtt_ms = rtt_ms
            return reply

    def _call_unlocked(
        self,
        header: dict[str, Any],
        arrays: dict[str, NDArray[Any]] | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
        if self._sock is None:
            raise ConnectionError("learner is not connected")
        try:
            self._sock.settimeout(timeout_s)
            send_frame(self._sock, header, arrays)
            return recv_frame(self._sock)
        except (ConnectionError, OSError):
            self._close_unlocked()
            raise

    def _call(
        self,
        header: dict[str, Any],
        arrays: dict[str, NDArray[Any]] | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
        with self._lock:
            return self._call_unlocked(header, arrays, timeout_s=timeout_s)

    def infer(
        self, req_id: int, delay: int, smoothing: SmoothingKind, arrays: dict[str, NDArray[Any]]
    ) -> tuple[NDArray[np.float32], dict[str, Any]]:
        reply, out = self._call(
            {"op": "infer", "id": req_id, "delay": delay, "smoothing": smoothing}, arrays
        )
        if "error" in reply:
            raise RuntimeError(str(reply["error"]))
        if "status" in reply:
            self.info = {**self.info, "status": reply["status"]}
        return np.asarray(out["actions"], dtype=np.float32), reply

    def upload_episode(
        self,
        hdf5_bytes: bytes,
        outcome: str,
        replay_of: int = -1,
        *,
        upload_id: str | None = None,
    ) -> dict[str, Any]:
        # Allow up to 60s per RPC in case finalizing triggers autonorm + model warmup.
        max_frame_bytes = min(MAX_ARRAY_BYTES, live_wire.MAX_ARRAY_BYTES)
        chunk_limit = max(1, min(64 * 1024 * 1024, max_frame_bytes // 2))
        if len(hdf5_bytes) <= chunk_limit:
            header: dict[str, Any] = {
                "op": "episode",
                "outcome": outcome,
                "replay_of": replay_of,
            }
            if upload_id is not None:
                header["upload_id"] = upload_id
            reply, _ = self._call(
                header,
                {"data": np.frombuffer(hdf5_bytes, dtype=np.uint8)},
                timeout_s=60.0,
            )
            if "error" in reply:
                raise RuntimeError(str(reply["error"]))
            self.info = {key: val for key, val in reply.items() if key != "saved_file"}
            return reply

        effective_upload_id = upload_id if upload_id else uuid.uuid4().hex
        total_bytes = len(hdf5_bytes)
        num_parts = (total_bytes + chunk_limit - 1) // chunk_limit
        reply = {}
        for part_index in range(num_parts):
            start_offset = part_index * chunk_limit
            end_offset = min(start_offset + chunk_limit, total_bytes)
            part_view = memoryview(hdf5_bytes)[start_offset:end_offset]
            chunk_header: dict[str, Any] = {
                "op": "episode_chunk",
                "upload_id": effective_upload_id,
                "part_index": part_index,
                "num_parts": num_parts,
                "outcome": outcome,
                "replay_of": replay_of,
            }
            reply, _ = self._call(
                chunk_header,
                {"data": np.frombuffer(part_view, dtype=np.uint8)},
                timeout_s=60.0,
            )
            if "error" in reply:
                raise RuntimeError(str(reply["error"]))
            if reply.get("saved_file") is not None:
                break
        self.info = {
            key: val
            for key, val in reply.items()
            if key not in ("saved_file", "part_index", "num_parts", "received_parts", "ok")
        }
        return reply

    def discard_last(
        self,
        expected_file: str | None = None,
        expected_upload_id: str | None = None,
    ) -> dict[str, Any]:
        header: dict[str, Any] = {"op": "discard_last"}
        if expected_file is not None:
            header["expected_file"] = expected_file
        if expected_upload_id is not None:
            header["expected_upload_id"] = expected_upload_id
        reply, _ = self._call(header, timeout_s=20.0)
        self.info = {key: val for key, val in reply.items() if key not in ("discarded", "error")}
        return reply

    def status(self, *, nonblocking: bool = False) -> dict[str, Any]:
        if nonblocking:
            if not self._lock.acquire(blocking=False):
                return dict(self.info)
            try:
                if self._sock is None:
                    return dict(self.info)
                reply, _ = self._call_unlocked({"op": "status"}, timeout_s=2.0)
                self.info = reply
                return reply
            finally:
                self._lock.release()
        reply, _ = self._call({"op": "status"})
        self.info = reply
        return reply

    def _close_unlocked(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def close(self) -> None:
        with self._lock:
            self._close_unlocked()
