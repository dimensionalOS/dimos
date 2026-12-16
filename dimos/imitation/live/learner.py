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

"""Online TCP learner server and offline training / fine-tuning entry points."""

from __future__ import annotations

from dataclasses import dataclass
import gc
import hashlib
import hmac
import ipaddress
import json
import os
from pathlib import Path
import secrets
import select
import socket
import ssl
import sys
import threading
import time
from typing import Any
import uuid

import numpy as np

from dimos.imitation.live.client import write_local_token
from dimos.imitation.live.episode import (
    compute_normalization,
    load_episode,
    save_bytes_atomic,
    validate_episode,
)
from dimos.inference.wire import (
    DEFAULT_LEARNER_PORT,
    MAX_EPISODE_BYTES,
    MAX_HELLO_HEADER_BYTES,
    recv_frame,
    send_frame,
)
from dimos.training.online.device import GpuProbeResult, probe_local_gpu
from dimos.training.online.spec import OnlineLearnerSpec, PrecisionMode, WeightSyncSpec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

MAX_CONCURRENT_STAGED_UPLOADS = 8
MAX_EPISODE_PARTS = 1024
STAGING_TTL_S = 600.0


@dataclass
class _StagedEpisode:
    upload_id: str
    path: Path
    num_parts: int
    next_part: int
    total_bytes: int
    outcome: str
    replay_of: int
    updated_at: float


def _is_loopback_host(host: str) -> bool:
    if host.strip().lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(host.strip()).is_loopback
    except ValueError:
        return False


def _wait_readable(conn: socket.socket, stop_event: threading.Event, idle_timeout_s: float) -> bool:
    """Wait until ``conn`` has buffered TLS data or OS-readable bytes, checking ``stop_event``."""
    deadline = time.monotonic() + idle_timeout_s if idle_timeout_s > 0 else None
    while not stop_event.is_set():
        pending_fn = getattr(conn, "pending", None)
        if callable(pending_fn):
            try:
                if pending_fn() > 0:
                    return True
            except (OSError, ValueError):
                return False
        poll_s = 0.2
        if deadline is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError("client idle timeout")
            poll_s = min(poll_s, remaining)
        try:
            readable, _, _ = select.select([conn], [], [], poll_s)
        except (OSError, ValueError):
            return False
        if readable:
            return not stop_event.is_set()
    return False


@dataclass(frozen=True)
class LearnerConfig:
    """Configuration for :class:`LiveLearnerServer` and :func:`train_offline`."""

    run_dir: Path
    host: str = "127.0.0.1"
    port: int = DEFAULT_LEARNER_PORT
    token: str = ""
    backend: str = "live_diffusion"
    autonorm: int = 10
    batch: int = 512
    micro: int = 64
    updates: int = 5
    candidates: int = 8
    replay_weight: int = 1
    drq_pad: int = 0
    include_policy: bool = False
    human_weight: int = 4
    policy_mask_s: float = 1.5
    min_rows: int = 1
    save_every_s: float = 300.0
    seed: int = 0
    precision: PrecisionMode = "auto"
    compile: bool = False
    device: str | None = None
    infer_device: str | None = None
    train_device: str | None = None
    sync_every: int = 1
    auto_probe: bool = False
    frozen: bool = False
    init_checkpoint: Path | None = None
    tls_cert: Path | None = None
    tls_key: Path | None = None
    allow_insecure_remote: bool = False
    hello_timeout_s: float = 5.0
    client_idle_timeout_s: float = 300.0
    max_clients: int = 16


class LiveLearnerServer:
    """TCP server that trains online in the background while serving low-latency action chunks."""

    def __init__(self, config: LearnerConfig) -> None:
        self.config = config
        self.run_dir = config.run_dir.expanduser().resolve()
        (self.run_dir / "episodes").mkdir(parents=True, exist_ok=True)
        self.spec: dict[str, Any] | None = None
        spec_path = self.run_dir / "spec.json"
        if spec_path.exists():
            self.spec = json.loads(spec_path.read_text(encoding="utf-8"))
        self.ledger: list[dict[str, Any]] = []
        ledger_path = self.run_dir / "episodes.jsonl"
        if ledger_path.exists():
            self.ledger = [
                json.loads(line)
                for line in ledger_path.read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]
        self.algo: OnlineLearnerSpec | None = None
        self.norm: dict[str, Any] | None = None
        self.probe: GpuProbeResult | None = (
            probe_local_gpu(run_benchmark=True) if config.auto_probe else None
        )
        self.status: dict[str, float | int] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._train_stop = threading.Event()
        self._stopped_once = False
        self._starting = False
        self._start_error: str | None = None
        self._train_error: str | None = None
        self._generation = uuid.uuid4().hex
        self._last_infer = 0.0
        self._start_thread: threading.Thread | None = None
        self._train_thread: threading.Thread | None = None
        self._listener: socket.socket | None = None
        self._bound_port = config.port
        self._active_token: str = self.config.token or secrets.token_urlsafe(24)
        self._auto_token_path: Path | None = None
        self._client_semaphore = threading.BoundedSemaphore(max(1, int(config.max_clients)))
        self._clients_lock = threading.Lock()
        self._client_socks: set[socket.socket] = set()
        self._client_threads: set[threading.Thread] = set()
        self._peer_counts: dict[str, int] = {}
        self._ssl_context = self._build_ssl_context()
        self._require_frozen_checkpoint()
        self._staging_dir = self.run_dir / "episodes" / ".staging"
        self._staging_lock = threading.Lock()
        self._staged_episodes: dict[str, _StagedEpisode] = {}
        if self._staging_dir.is_dir():
            for leftover in self._staging_dir.glob("*.part"):
                leftover.unlink(missing_ok=True)

        if self.spec is not None and (self.run_dir / "norm.json").exists():
            with self._lock:
                self._launch_algorithm()

    def _build_ssl_context(self) -> ssl.SSLContext | None:
        is_remote = not _is_loopback_host(self.config.host)
        if is_remote and not self.config.token:
            raise ValueError(
                "Refusing to expose an unauthenticated non-loopback learner; set LI_TOKEN "
                "with --tls-cert/--tls-key, or bind to 127.0.0.1 with an SSH tunnel"
            )
        if self.config.tls_cert is None and self.config.tls_key is None:
            if is_remote and not self.config.allow_insecure_remote:
                raise ValueError(
                    "Refusing to serve LI_TOKEN over unencrypted non-loopback TCP; bind to "
                    "127.0.0.1 with an SSH tunnel, pass --tls-cert/--tls-key, or set "
                    "allow_insecure_remote=True for a trusted private LAN"
                )
            if is_remote and self.config.allow_insecure_remote:
                logger.warning(
                    "serving non-loopback learner without TLS (trusted private LAN only)",
                    host=self.config.host,
                    port=self.config.port,
                )
            return None
        if self.config.tls_cert is None or self.config.tls_key is None:
            raise ValueError("both tls_cert and tls_key must be provided to enable TLS")
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.minimum_version = ssl.TLSVersion.TLSv1_2
        ctx.load_cert_chain(
            certfile=str(self.config.tls_cert.expanduser()),
            keyfile=str(self.config.tls_key.expanduser()),
        )
        return ctx

    @property
    def port(self) -> int:
        return self._bound_port

    def _runtime_config(self) -> Any:
        from dimos.training.online.runtime import OnlineRuntimeConfig

        return OnlineRuntimeConfig(
            batch=self.config.batch,
            micro=self.config.micro,
            updates=self.config.updates,
            candidates=self.config.candidates,
            replay_weight=self.config.replay_weight,
            drq_pad=self.config.drq_pad,
            include_policy=self.config.include_policy,
            human_weight=self.config.human_weight,
            policy_mask_s=self.config.policy_mask_s,
            min_rows=self.config.min_rows,
            seed=self.config.seed,
            precision=self.config.precision,
            compile=self.config.compile,
            device=self.config.device,
            infer_device=self.config.infer_device,
            train_device=self.config.train_device,
            sync_every=self.config.sync_every,
            frozen=self.config.frozen,
        )

    def _require_frozen_checkpoint(self) -> None:
        if not self.config.frozen:
            return
        has_run_ckpt = (self.run_dir / "checkpoint.pt").is_file()
        has_init_ckpt = (
            self.config.init_checkpoint is not None
            and Path(self.config.init_checkpoint).expanduser().is_file()
        )
        if not has_run_ckpt and not has_init_ckpt:
            raise FileNotFoundError(
                f"frozen mode requires an existing checkpoint.pt in {self.run_dir} "
                "or --init-checkpoint"
            )

    def _launch_algorithm(self) -> None:
        """Start model initialization + warmup on a background thread (never blocks episode RPC)."""
        if self._stop.is_set() or self._starting or self.algo is not None or self.spec is None:
            return
        if not (self.run_dir / "norm.json").exists():
            return
        self._require_frozen_checkpoint()
        self._starting = True
        self._start_thread = threading.Thread(
            target=self._start_algorithm, daemon=True, name="LiveLearner-init"
        )
        self._start_thread.start()

    def _start_algorithm(self) -> None:
        algo: OnlineLearnerSpec | None = None
        published = False
        try:
            from dimos.training.online.registry import build_learner

            if self._stop.is_set() or self.algo is not None or self.spec is None:
                return
            norm_path = self.run_dir / "norm.json"
            if not norm_path.exists():
                return
            self._require_frozen_checkpoint()
            norm = json.loads(norm_path.read_text(encoding="utf-8"))
            if self._stop.is_set():
                return
            algo = build_learner(self.config.backend, self.spec, norm, self._runtime_config())
            ckpt_path = self.run_dir / "checkpoint.pt"
            if ckpt_path.is_file():
                algo.load_checkpoint(ckpt_path, weights_only_init=False)
                logger.info("restored checkpoint", path=str(ckpt_path), updates=algo.updates)
            elif self.config.init_checkpoint is not None:
                init_path = self.config.init_checkpoint.expanduser().resolve()
                if not algo.load_checkpoint(init_path, weights_only_init=True):
                    raise FileNotFoundError(f"init checkpoint not found: {init_path}")
                logger.info("initialized weights for fine-tuning", init_checkpoint=str(init_path))
            elif self.config.frozen:
                raise FileNotFoundError(
                    f"frozen mode requires an existing checkpoint.pt in {self.run_dir} "
                    "or --init-checkpoint"
                )

            with self._lock:
                if self._stop.is_set() or self.algo is not None:
                    return
                if not self.config.frozen:
                    for entry in self.ledger:
                        if self._stop.is_set():
                            return
                        ep = load_episode(self.run_dir / "episodes" / entry["file"])
                        ep["attrs"].setdefault("outcome", entry.get("outcome", ""))
                        algo.add_episode(ep)
                if self._stop.is_set():
                    return
                self.algo = algo
                self.norm = norm
                self._generation = uuid.uuid4().hex
                published = True
                self._start_error = None
                self._train_error = None
                self.status = {"updates": algo.updates, "rows": algo.num_rows}
            if self._stop.is_set():
                return
            gc.collect()
            if not self._stop.is_set():
                gc.freeze()
            with self._lock:
                if not self.config.frozen and not self._stop.is_set() and self.algo is algo:
                    train_stop = threading.Event()
                    self._train_stop = train_stop
                    self._train_thread = threading.Thread(
                        target=self._train_loop,
                        args=(algo, train_stop),
                        daemon=True,
                        name="LiveLearner-train",
                    )
                    self._train_thread.start()
        except Exception as exc:
            self._start_error = str(exc)
            logger.error("live learner algorithm startup failed", error=str(exc))
        finally:
            if algo is not None and not published:
                algo.close()
            self._starting = False

    def _train_loop(
        self,
        algo: OnlineLearnerSpec | None = None,
        stop_event: threading.Event | None = None,
    ) -> None:
        if self.config.frozen:
            return
        last_save = time.monotonic()
        blocks = 0
        local_stop = stop_event if stop_event is not None else self._train_stop
        while not self._stop.is_set() and not local_stop.is_set():
            active_algo = algo if algo is not None else self.algo
            if active_algo is None or self.algo is not active_algo:
                if algo is not None:
                    return
                time.sleep(0.05)
                continue
            try:
                stats = active_algo.train_block(stop_event=local_stop)
            except Exception as exc:
                self._train_error = str(exc)
                logger.error("live training loop failed", error=str(exc))
                return
            if stats is None:
                if self._stop.is_set() or local_stop.is_set():
                    return
                time.sleep(0.05)
                continue
            self.status = stats
            blocks += 1
            if blocks % 20 == 0:
                logger.info(
                    "live training progress",
                    blocks=blocks,
                    updates=stats["updates"],
                    loss=round(float(stats["loss"]), 4),
                    rows=stats["rows"],
                    samples_per_s=round(float(stats["samples_per_s"]), 1),
                )
            if (
                not self._stop.is_set()
                and not local_stop.is_set()
                and time.monotonic() - last_save >= self.config.save_every_s
                and time.monotonic() - self._last_infer > 2.0
            ):
                try:
                    self.save()
                except Exception as exc:
                    self._train_error = str(exc)
                    logger.error("periodic live checkpoint save failed", error=str(exc))
                    return
                last_save = time.monotonic()

    def _state(self) -> dict[str, Any]:
        state: dict[str, Any] = {
            "ready": self.algo is not None and self._train_error is None,
            "frozen": self.config.frozen,
            "backend": self.config.backend,
            "generation": self._generation,
            "episodes": len(self.ledger),
            "autonorm": self.config.autonorm,
            "status": self.status,
        }
        if self.probe is not None:
            state["probe"] = self.probe.to_dict()
        if self._start_error is not None:
            state["start_error"] = self._start_error
        if self._train_error is not None:
            state["error"] = self._train_error
        return state

    def _hello(self, header: dict[str, Any]) -> dict[str, Any]:
        spec_keys = (
            "rate",
            "chunk",
            "execute",
            "dim",
            "image_shape",
            "bounds",
            "step",
            "accel_limits",
            "cameras",
            "joint_names",
        )
        incoming_spec = {key: val for key, val in header.items() if key not in ("op", "token")}
        with self._lock:
            if self.spec is None:
                self.spec = incoming_spec
                (self.run_dir / "spec.json").write_text(
                    json.dumps(self.spec, indent=1) + "\n", encoding="utf-8"
                )
            else:
                saved_core = {key: self.spec.get(key) for key in spec_keys if key in self.spec}
                inc_core = {
                    key: incoming_spec.get(key) for key in spec_keys if key in incoming_spec
                }
                if saved_core != inc_core:
                    raise ValueError(
                        f"robot settings differ from saved spec.json in {self.run_dir}"
                    )
            if self.algo is None and (self.run_dir / "norm.json").exists():
                self._launch_algorithm()
            return self._state()

    def _cleanup_staged_unlocked(
        self, upload_id: str, expected: _StagedEpisode | None = None
    ) -> None:
        current = self._staged_episodes.get(upload_id)
        if current is None:
            return
        if expected is not None and current is not expected:
            return
        self._staged_episodes.pop(upload_id, None)
        current.path.unlink(missing_ok=True)

    def _evict_expired_staged_unlocked(self, now: float) -> None:
        expired_ids = [
            uid
            for uid, staged in self._staged_episodes.items()
            if (now - staged.updated_at) > STAGING_TTL_S
        ]
        for uid in expired_ids:
            self._cleanup_staged_unlocked(uid)

    def _commit_episode_from_path(
        self,
        staged_path: Path,
        *,
        outcome: str,
        replay_of: int,
        upload_id: str | None,
    ) -> dict[str, Any]:
        with self._lock:
            if upload_id is not None:
                for existing in reversed(self.ledger):
                    if existing.get("upload_id") == upload_id:
                        return {**self._state(), "saved_file": str(existing["file"])}
            spec_snapshot = self.spec

        ep = load_episode(staged_path)
        validate_episode(ep, spec=spec_snapshot)

        with self._lock:
            if upload_id is not None:
                for existing in reversed(self.ledger):
                    if existing.get("upload_id") == upload_id:
                        return {**self._state(), "saved_file": str(existing["file"])}
            if self.spec != spec_snapshot:
                validate_episode(ep, spec=self.spec)

            idx = len(self.ledger)
            filename = f"{idx:06d}.hdf5"
            ep_path = self.run_dir / "episodes" / filename
            ep_path.parent.mkdir(parents=True, exist_ok=True)
            entry: dict[str, Any] = {
                "file": filename,
                "outcome": outcome,
                "replay_of": replay_of,
                "rows": len(ep["qpos"]),
                "human": float(ep["human"].mean()) if len(ep["human"]) else 0.0,
            }
            if upload_id is not None:
                entry["upload_id"] = upload_id
            entry_line = json.dumps(entry, allow_nan=False) + "\n"

            norm_json: str | None = None
            if self.algo is None and not self._starting:
                usable = [
                    item
                    for item in (*self.ledger, entry)
                    if item["outcome"] == "success"
                    and item["replay_of"] < 0
                    and item["human"] > 0.0
                ]
                if len(usable) >= self.config.autonorm:
                    autonorm_eps = [
                        ep
                        if item is entry
                        else load_episode(self.run_dir / "episodes" / item["file"])
                        for item in usable[: self.config.autonorm]
                    ]
                    bounds = self.spec.get("bounds") if self.spec is not None else None
                    norm = compute_normalization(autonorm_eps, bounds=bounds)
                    norm_json = json.dumps(norm, indent=1, allow_nan=False) + "\n"

            ledger_path = self.run_dir / "episodes.jsonl"
            norm_path = self.run_dir / "norm.json"
            replaced = False
            ledger_appended = False
            norm_written = False
            try:
                os.replace(staged_path, ep_path)
                replaced = True
                self.ledger.append(entry)
                ledger_appended = True
                with ledger_path.open("a", encoding="utf-8") as handle:
                    handle.write(entry_line)
                if norm_json is not None:
                    save_bytes_atomic(norm_path, norm_json.encode("utf-8"))
                    norm_written = True
                    self._launch_algorithm()
                elif self.algo is not None and not self.config.frozen:
                    self.algo.add_episode(ep)
            except Exception:
                if norm_written:
                    norm_path.unlink(missing_ok=True)
                if ledger_appended:
                    self.ledger.pop()
                    if self.ledger:
                        ledger_bytes = "".join(
                            json.dumps(item) + "\n" for item in self.ledger
                        ).encode("utf-8")
                        save_bytes_atomic(ledger_path, ledger_bytes)
                    else:
                        ledger_path.unlink(missing_ok=True)
                if replaced:
                    ep_path.unlink(missing_ok=True)
                raise
            return {**self._state(), "saved_file": filename}

    def _receive_episode(self, header: dict[str, Any], arrays: dict[str, Any]) -> dict[str, Any]:
        if "data" not in arrays:
            return {"error": "invalid episode payload: missing data array"}
        raw = bytes(arrays["data"].tobytes())
        raw_upload_id = header.get("upload_id")
        upload_id = str(raw_upload_id) if raw_upload_id else None
        outcome = str(header.get("outcome", "success"))
        try:
            replay_of = int(header.get("replay_of", -1))
        except (TypeError, ValueError) as exc:
            return {"error": f"invalid episode payload: {exc}"}
        with self._lock:
            if upload_id is not None:
                for existing in reversed(self.ledger):
                    if existing.get("upload_id") == upload_id:
                        return {**self._state(), "saved_file": str(existing["file"])}
        self._staging_dir.mkdir(parents=True, exist_ok=True)
        staged_path = self._staging_dir / f"single_{uuid.uuid4().hex}.hdf5.part"
        try:
            staged_path.write_bytes(raw)
            return self._commit_episode_from_path(
                staged_path,
                outcome=outcome,
                replay_of=replay_of,
                upload_id=upload_id,
            )
        except (OSError, KeyError, ValueError, TypeError, IndexError) as exc:
            return {"error": f"invalid episode payload: {exc}"}
        finally:
            staged_path.unlink(missing_ok=True)

    def _receive_episode_chunk(
        self,
        header: dict[str, Any],
        arrays: dict[str, Any],
        conn_staged: dict[str, _StagedEpisode],
    ) -> dict[str, Any]:
        raw_upload_id = header.get("upload_id")
        if not isinstance(raw_upload_id, str) or not raw_upload_id:
            return {"error": "episode_chunk requires a non-empty upload_id"}
        upload_id = raw_upload_id
        try:
            part_index = int(header["part_index"])
            num_parts = int(header["num_parts"])
        except (KeyError, TypeError, ValueError):
            return {"error": "episode_chunk requires integer part_index and num_parts"}
        if num_parts < 1 or num_parts > MAX_EPISODE_PARTS:
            return {
                "error": f"episode_chunk num_parts {num_parts} outside [1, {MAX_EPISODE_PARTS}]"
            }
        if part_index < 0 or part_index >= num_parts:
            return {"error": f"episode_chunk part_index {part_index} outside [0, {num_parts})"}
        if "data" not in arrays:
            return {"error": "episode_chunk missing data array"}
        chunk_bytes = bytes(arrays["data"].tobytes())
        if not chunk_bytes:
            return {"error": "episode_chunk data must be non-empty"}
        outcome = str(header.get("outcome", "success"))
        try:
            replay_of = int(header.get("replay_of", -1))
        except (TypeError, ValueError) as exc:
            return {"error": f"invalid episode payload: {exc}"}

        existing_file: str | None = None
        existing_state: dict[str, Any] | None = None
        with self._lock:
            for existing in reversed(self.ledger):
                if existing.get("upload_id") == upload_id:
                    existing_file = str(existing["file"])
                    existing_state = self._state()
                    break
        if existing_file is not None and existing_state is not None:
            with self._staging_lock:
                self._cleanup_staged_unlocked(upload_id)
                conn_staged.pop(upload_id, None)
            return {**existing_state, "saved_file": existing_file}

        completed_staged: _StagedEpisode | None = None
        now = time.monotonic()
        with self._staging_lock:
            self._evict_expired_staged_unlocked(now)
            if part_index == 0:
                self._cleanup_staged_unlocked(upload_id)
                conn_staged.pop(upload_id, None)
                if len(self._staged_episodes) >= MAX_CONCURRENT_STAGED_UPLOADS:
                    return {
                        "error": (
                            f"too many concurrent staged episode uploads "
                            f"(limit {MAX_CONCURRENT_STAGED_UPLOADS})"
                        )
                    }
                if len(chunk_bytes) > MAX_EPISODE_BYTES:
                    return {"error": f"episode exceeds maximum size {MAX_EPISODE_BYTES}"}
                self._staging_dir.mkdir(parents=True, exist_ok=True)
                digest = hashlib.sha256(upload_id.encode("utf-8")).hexdigest()[:24]
                stage_path = self._staging_dir / f"chunk_{digest}_{uuid.uuid4().hex[:8]}.hdf5.part"
                try:
                    stage_path.write_bytes(chunk_bytes)
                except OSError:
                    stage_path.unlink(missing_ok=True)
                    raise
                staged = _StagedEpisode(
                    upload_id=upload_id,
                    path=stage_path,
                    num_parts=num_parts,
                    next_part=1,
                    total_bytes=len(chunk_bytes),
                    outcome=outcome,
                    replay_of=replay_of,
                    updated_at=now,
                )
                self._staged_episodes[upload_id] = staged
                conn_staged[upload_id] = staged
            else:
                staged_opt = self._staged_episodes.get(upload_id)
                if staged_opt is None:
                    return {"error": f"unknown staged upload {upload_id!r}"}
                staged = staged_opt
                if (
                    staged.num_parts != num_parts
                    or staged.next_part != part_index
                    or staged.outcome != outcome
                    or staged.replay_of != replay_of
                ):
                    self._cleanup_staged_unlocked(upload_id, expected=staged)
                    conn_staged.pop(upload_id, None)
                    return {"error": f"unexpected chunk {part_index}/{num_parts} for {upload_id!r}"}
                if staged.total_bytes + len(chunk_bytes) > MAX_EPISODE_BYTES:
                    self._cleanup_staged_unlocked(upload_id, expected=staged)
                    conn_staged.pop(upload_id, None)
                    return {"error": f"episode exceeds maximum size {MAX_EPISODE_BYTES}"}
                try:
                    with staged.path.open("ab") as handle:
                        handle.write(chunk_bytes)
                except OSError:
                    self._cleanup_staged_unlocked(upload_id, expected=staged)
                    conn_staged.pop(upload_id, None)
                    raise
                staged.next_part += 1
                staged.total_bytes += len(chunk_bytes)
                staged.updated_at = now

            if staged.next_part < staged.num_parts:
                return {
                    "ok": True,
                    "part_index": part_index,
                    "num_parts": num_parts,
                    "received_parts": staged.next_part,
                }
            self._staged_episodes.pop(upload_id, None)
            conn_staged.pop(upload_id, None)
            completed_staged = staged

        try:
            return self._commit_episode_from_path(
                completed_staged.path,
                outcome=completed_staged.outcome,
                replay_of=completed_staged.replay_of,
                upload_id=completed_staged.upload_id,
            )
        except (OSError, KeyError, ValueError, TypeError, IndexError) as exc:
            return {"error": f"invalid episode payload: {exc}"}
        finally:
            completed_staged.path.unlink(missing_ok=True)

    def _discard_last_episode(
        self,
        expected_file: str | None = None,
        expected_upload_id: str | None = None,
    ) -> dict[str, Any]:
        """Remove the most recently saved episode from disk, ledger, and replay buffer."""
        start_thread = self._start_thread
        if start_thread is not None and start_thread.is_alive():
            start_thread.join(timeout=15.0)
        algo_to_close: OnlineLearnerSpec | None = None
        train_thread: threading.Thread | None = None
        with self._lock:
            if not self.ledger:
                return {**self._state(), "discarded": None}
            last_entry = self.ledger[-1]
            last_file = str(last_entry["file"])
            if expected_file is not None and last_file != expected_file:
                return {
                    **self._state(),
                    "discarded": None,
                    "error": f"last saved episode is {last_file!r}, not {expected_file!r}",
                }
            if expected_upload_id is not None and last_entry.get("upload_id") != expected_upload_id:
                present_earlier = any(
                    item.get("upload_id") == expected_upload_id for item in self.ledger[:-1]
                )
                if present_earlier:
                    return {
                        **self._state(),
                        "discarded": None,
                        "error": f"upload {expected_upload_id!r} is not the last saved episode",
                    }
                return {**self._state(), "discarded": None}
            removed = self.ledger.pop()
            ep_path = self.run_dir / "episodes" / str(removed["file"])
            ep_path.unlink(missing_ok=True)
            ledger_bytes = "".join(json.dumps(item) + "\n" for item in self.ledger).encode("utf-8")
            save_bytes_atomic(self.run_dir / "episodes.jsonl", ledger_bytes)
            usable_count = sum(
                1
                for item in self.ledger
                if item.get("outcome") == "success"
                and int(item.get("replay_of", -1)) < 0
                and float(item.get("human", 0.0)) > 0.0
            )
            if not self.config.frozen and usable_count < self.config.autonorm:
                self._train_stop.set()
                train_thread = self._train_thread
                self._train_thread = None
                algo_to_close = self.algo
                self.algo = None
                self.norm = None
                self._generation = uuid.uuid4().hex
                self.status = {}
                self._start_error = None
                self._train_error = None
                (self.run_dir / "norm.json").unlink(missing_ok=True)
            elif self.algo is not None and not self.config.frozen:
                self.algo.pop_last_episode()
                self.status = {**self.status, "rows": self.algo.num_rows}
            reply = {**self._state(), "discarded": removed["file"]}

        if train_thread is not None and train_thread.is_alive():
            train_thread.join(timeout=15.0)
        if algo_to_close is not None:
            if train_thread is not None and train_thread.is_alive():
                logger.warning(
                    "training thread did not exit during discard reset; skipping algo.close()"
                )
            else:
                algo_to_close.close()
        return reply

    def save(self) -> bool:
        if self.algo is None:
            return False
        self.algo.save_checkpoint(self.run_dir)
        return True

    def stop(self) -> None:
        """Stop the training thread, save checkpoint if ready, and close the listener."""
        with self._clients_lock:
            self._stop.set()
            self._train_stop.set()
            active_socks = list(self._client_socks)
            active_threads = list(self._client_threads)
        listener = self._listener
        if listener is not None:
            try:
                listener.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                listener.close()
            except OSError:
                pass
        for client_sock in active_socks:
            try:
                client_sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                client_sock.close()
            except OSError:
                pass
        current_thread = threading.current_thread()
        for client_thread in active_threads:
            if client_thread is not current_thread and client_thread.is_alive():
                client_thread.join(timeout=5.0)
        start_thread = self._start_thread
        if (
            start_thread is not None
            and start_thread is not current_thread
            and start_thread.is_alive()
        ):
            start_thread.join(timeout=15.0)
        self._train_stop.set()
        train_thread = self._train_thread
        if (
            train_thread is not None
            and train_thread is not current_thread
            and train_thread.is_alive()
        ):
            train_thread.join(timeout=15.0)
        train_still_alive = (
            train_thread is not None
            and train_thread is not current_thread
            and train_thread.is_alive()
        )
        gc.unfreeze()
        with self._staging_lock:
            for uid in list(self._staged_episodes):
                self._cleanup_staged_unlocked(uid)
        algo_to_close: OnlineLearnerSpec | None = None
        should_save = False
        with self._lock:
            if self.algo is not None:
                algo_to_close = self.algo
                self.algo = None
                self.norm = None
                should_save = (not self._stopped_once) and (not self.config.frozen)
            self._stopped_once = True
        if self._auto_token_path is not None:
            self._auto_token_path.unlink(missing_ok=True)
            self._auto_token_path = None
        if algo_to_close is not None:
            if should_save:
                algo_to_close.save_checkpoint(self.run_dir)
            if train_still_alive:
                logger.warning(
                    "training thread did not exit before stop timeout; skipping algo.close()"
                )
            else:
                algo_to_close.close()

    def _wait_readable(self, conn: socket.socket, idle_timeout_s: float) -> bool:
        return _wait_readable(conn, self._stop, idle_timeout_s)

    def _peer_ip_limit(self, peer_ip: str) -> int | None:
        if not peer_ip:
            return None
        try:
            addr = ipaddress.ip_address(peer_ip)
            if addr.is_loopback or (
                isinstance(addr, ipaddress.IPv6Address)
                and addr.ipv4_mapped is not None
                and addr.ipv4_mapped.is_loopback
            ):
                return None
        except ValueError:
            pass
        return max(2, self.config.max_clients // 4)

    def _release_peer_unlocked(self, peer_ip: str) -> None:
        if not peer_ip:
            return
        remaining = self._peer_counts.get(peer_ip, 0) - 1
        if remaining > 0:
            self._peer_counts[peer_ip] = remaining
        else:
            self._peer_counts.pop(peer_ip, None)

    def _complete_tls_handshake(self, wrapped: ssl.SSLSocket, deadline: float | None) -> bool:
        wrapped.setblocking(False)
        while not self._stop.is_set():
            try:
                wrapped.do_handshake()
                rem = max(0.001, deadline - time.monotonic()) if deadline is not None else None
                wrapped.settimeout(rem)
                return True
            except ssl.SSLWantReadError:
                wait_read, wait_write = True, False
            except ssl.SSLWantWriteError:
                wait_read, wait_write = False, True
            poll_s = 0.2
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise TimeoutError("TLS handshake timeout")
                poll_s = min(poll_s, remaining)
            select.select(
                [wrapped] if wait_read else [],
                [wrapped] if wait_write else [],
                [],
                poll_s,
            )
        return False

    def _handle_client(self, sock: socket.socket, peer_ip: str = "") -> None:
        conn: socket.socket = sock
        conn_staged: dict[str, _StagedEpisode] = {}
        try:
            with self._clients_lock:
                if self._stop.is_set():
                    return
                self._client_socks.add(conn)
            hello_timeout_s = self.config.hello_timeout_s
            hello_deadline = (time.monotonic() + hello_timeout_s) if hello_timeout_s > 0 else None
            conn.settimeout(hello_timeout_s if hello_timeout_s > 0 else None)
            if self._ssl_context is not None:
                wrapped = self._ssl_context.wrap_socket(
                    conn, server_side=True, do_handshake_on_connect=False
                )
                with self._clients_lock:
                    self._client_socks.discard(conn)
                    conn = wrapped
                    if self._stop.is_set():
                        return
                    self._client_socks.add(conn)
                if not self._complete_tls_handshake(wrapped, hello_deadline):
                    return
            if hello_deadline is not None:
                remaining = hello_deadline - time.monotonic()
                if remaining <= 0.0:
                    return
                wait_timeout_s = remaining
            else:
                wait_timeout_s = 0.0
            if not self._wait_readable(conn, wait_timeout_s):
                return
            header, _ = recv_frame(
                conn,
                max_header_bytes=MAX_HELLO_HEADER_BYTES,
                allow_arrays=False,
                deadline=hello_deadline,
            )
            provided_token = header.get("token")
            if not isinstance(provided_token, str) or not hmac.compare_digest(
                provided_token, self._active_token
            ):
                return
            try:
                send_frame(conn, self._hello(header))
            except (FileNotFoundError, ValueError) as exc:
                send_frame(conn, {"error": str(exc)})
                return
            idle_timeout_s = self.config.client_idle_timeout_s
            conn.settimeout(idle_timeout_s if idle_timeout_s > 0 else None)
            while not self._stop.is_set():
                if not self._wait_readable(conn, idle_timeout_s):
                    return
                header, arrays = recv_frame(conn)
                op = header.get("op")
                if op == "infer":
                    self._last_infer = time.monotonic()
                    active_algo = self.algo
                    if active_algo is None or self._train_error is not None:
                        err_msg = (
                            f"learner training failed: {self._train_error}"
                            if self._train_error is not None
                            else (
                                f"learner startup failed: {self._start_error}"
                                if self._start_error is not None
                                else "waiting for normalization"
                            )
                        )
                        send_frame(conn, {"error": err_msg})
                        continue
                    t0 = time.monotonic()
                    actions, reply = active_algo.infer(header, arrays)
                    send_frame(
                        conn,
                        {
                            **reply,
                            "id": header.get("id", 0),
                            "status": self.status,
                            "learner_ms": 1000.0 * (time.monotonic() - t0),
                        },
                        {"actions": actions},
                    )
                elif op == "episode":
                    send_frame(conn, self._receive_episode(header, arrays))
                elif op == "episode_chunk":
                    send_frame(conn, self._receive_episode_chunk(header, arrays, conn_staged))
                elif op == "discard_last":
                    expected_raw = header.get("expected_file")
                    expected_file = str(expected_raw) if expected_raw is not None else None
                    upload_raw = header.get("expected_upload_id")
                    expected_upload_id = str(upload_raw) if upload_raw is not None else None
                    send_frame(
                        conn,
                        self._discard_last_episode(
                            expected_file=expected_file,
                            expected_upload_id=expected_upload_id,
                        ),
                    )
                elif op == "status":
                    send_frame(conn, self._state())
                elif op == "ping":
                    send_frame(conn, {"ok": True, "ts": header.get("ts", 0.0)})
                elif op == "pull_weights":
                    with self._lock:
                        active_algo = self.algo
                        current_gen = self._generation
                        train_error = self._train_error
                    if (
                        active_algo is None
                        or train_error is not None
                        or not isinstance(active_algo, WeightSyncSpec)
                    ):
                        pull_reply: dict[str, Any] = {
                            "ready": False,
                            "updates": 0,
                            "changed": False,
                            "generation": current_gen,
                        }
                        if train_error is not None:
                            pull_reply["error"] = train_error
                        send_frame(conn, pull_reply)
                        continue
                    since = int(header.get("since_updates", -1))
                    client_gen = header.get("generation")
                    same_gen = client_gen is None or client_gen == current_gen
                    if same_gen and active_algo.updates <= since:
                        send_frame(
                            conn,
                            {
                                "ready": True,
                                "updates": active_algo.updates,
                                "changed": False,
                                "generation": current_gen,
                            },
                        )
                        continue
                    raw, upd = active_algo.export_trainable_bytes(
                        half=bool(header.get("half", True))
                    )
                    send_frame(
                        conn,
                        {
                            "ready": True,
                            "updates": upd,
                            "changed": True,
                            "generation": current_gen,
                            "bytes": len(raw),
                            "status": self.status,
                        },
                        {"weights": np.frombuffer(raw, dtype=np.uint8)},
                    )
                elif op in ("save", "quit"):
                    saved = self.save() if not self.config.frozen else False
                    send_frame(conn, {"saved": saved})
                    if op == "quit":
                        self._stop.set()
                        if self._listener is not None:
                            try:
                                self._listener.close()
                            except OSError:
                                pass
                        return
        except (ConnectionError, OSError, TimeoutError, ValueError):
            return
        finally:
            if conn_staged:
                with self._staging_lock:
                    for uid, staged in list(conn_staged.items()):
                        self._cleanup_staged_unlocked(uid, expected=staged)
                    conn_staged.clear()
            try:
                conn.close()
            except OSError:
                pass
            with self._clients_lock:
                self._client_socks.discard(sock)
                self._client_socks.discard(conn)
                self._client_threads.discard(threading.current_thread())
                self._release_peer_unlocked(peer_ip)
                self._client_semaphore.release()

    def bind(self) -> int:
        """Bind and listen on ``config.host:config.port``; returns the bound port."""
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((self.config.host, self.config.port))
        listener.listen()
        listener.settimeout(0.5)
        self._listener = listener
        self._bound_port = int(listener.getsockname()[1])
        if not self.config.token:
            self._auto_token_path = write_local_token(self._bound_port, self._active_token)
            logger.info(
                "auto-generated loopback auth token",
                token_file=str(self._auto_token_path),
            )
        return self._bound_port

    def serve(self) -> None:
        """Accept client connections until ``stop()`` or ``Ctrl+C``."""
        sys.setswitchinterval(5e-4)
        if self._listener is None:
            self.bind()
        assert self._listener is not None
        logger.info(
            "live learner listening",
            host=self.config.host,
            port=self._bound_port,
            run_dir=str(self.run_dir),
            frozen=self.config.frozen,
        )
        try:
            while not self._stop.is_set():
                try:
                    sock, peer_addr = self._listener.accept()
                except TimeoutError:
                    continue
                except OSError:
                    break
                peer_ip = str(peer_addr[0]) if peer_addr else ""
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                per_ip_limit = self._peer_ip_limit(peer_ip)
                with self._clients_lock:
                    if self._stop.is_set():
                        try:
                            sock.close()
                        except OSError:
                            pass
                        break
                    current_for_peer = self._peer_counts.get(peer_ip, 0)
                    if per_ip_limit is not None and current_for_peer >= per_ip_limit:
                        logger.warning(
                            "rejecting learner client: per-IP connection limit reached",
                            peer_ip=peer_ip,
                            max_clients_per_ip=per_ip_limit,
                        )
                        try:
                            sock.close()
                        except OSError:
                            pass
                        continue
                    if not self._client_semaphore.acquire(blocking=False):
                        logger.warning(
                            "rejecting learner client: max concurrent connections reached",
                            max_clients=self.config.max_clients,
                        )
                        try:
                            sock.close()
                        except OSError:
                            pass
                        continue
                    if peer_ip:
                        self._peer_counts[peer_ip] = current_for_peer + 1
                    client_thread = threading.Thread(
                        target=self._handle_client, args=(sock, peer_ip), daemon=True
                    )
                    self._client_socks.add(sock)
                    self._client_threads.add(client_thread)
                    try:
                        client_thread.start()
                    except RuntimeError:
                        self._client_socks.discard(sock)
                        self._client_threads.discard(client_thread)
                        self._release_peer_unlocked(peer_ip)
                        try:
                            sock.close()
                        except OSError:
                            pass
                        self._client_semaphore.release()
                        raise
        except KeyboardInterrupt:
            logger.info("live learner interrupted; saving checkpoint")
        finally:
            self.stop()


def train_offline(
    config: LearnerConfig,
    *,
    steps: int = 5000,
    log_every: int = 100,
    save_every_steps: int = 1000,
) -> dict[str, float | int]:
    """Train from scratch or fine-tune from ``config.init_checkpoint`` offline, then free GPU."""
    from dimos.training.online.registry import build_learner
    from dimos.training.online.runtime import OnlineRuntimeConfig

    run_dir = config.run_dir.expanduser().resolve()
    spec = json.loads((run_dir / "spec.json").read_text(encoding="utf-8"))
    norm = json.loads((run_dir / "norm.json").read_text(encoding="utf-8"))
    ledger = [
        json.loads(line)
        for line in (run_dir / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]

    runtime_cfg = OnlineRuntimeConfig(
        batch=config.batch,
        micro=config.micro,
        updates=min(log_every, steps),
        candidates=config.candidates,
        replay_weight=config.replay_weight,
        drq_pad=config.drq_pad,
        include_policy=config.include_policy,
        human_weight=config.human_weight,
        policy_mask_s=config.policy_mask_s,
        min_rows=config.min_rows,
        seed=config.seed,
        precision=config.precision,
        compile=config.compile,
        device=config.device,
        infer_device=config.infer_device,
        train_device=config.train_device,
        sync_every=config.sync_every,
    )
    algo = build_learner(config.backend, spec, norm, runtime_cfg)
    try:
        ckpt_path = run_dir / "checkpoint.pt"
        if ckpt_path.exists():
            algo.load_checkpoint(ckpt_path, weights_only_init=False)
            logger.info("resumed offline checkpoint", updates=algo.updates, path=str(ckpt_path))
        elif config.init_checkpoint is not None:
            init_path = config.init_checkpoint.expanduser().resolve()
            if not algo.load_checkpoint(init_path, weights_only_init=True):
                raise FileNotFoundError(f"init checkpoint not found: {init_path}")
            logger.info("loaded weights for offline fine-tuning", init_checkpoint=str(init_path))

        for entry in ledger:
            ep = load_episode(run_dir / "episodes" / entry["file"])
            ep["attrs"].setdefault("outcome", entry.get("outcome", ""))
            algo.add_episode(ep)
        if algo.num_rows == 0:
            raise RuntimeError(f"no usable training rows found in {run_dir}")

        last_stats: dict[str, float | int] = {
            "updates": algo.updates,
            "rows": algo.num_rows,
            "loss": 0.0,
        }
        last_save = algo.updates
        while algo.updates < steps:
            block_updates = min(log_every, steps - algo.updates)
            stats = algo.train_block(updates=block_updates)
            if stats is None:
                break
            last_stats = stats
            logger.info(
                "offline training progress",
                updates=stats["updates"],
                target_steps=steps,
                loss=round(float(stats["loss"]), 4),
                samples_per_s=round(float(stats["samples_per_s"]), 1),
            )
            if algo.updates - last_save >= save_every_steps:
                algo.save_checkpoint(run_dir)
                last_save = algo.updates

        algo.save_checkpoint(run_dir)
        return last_stats
    finally:
        algo.close()
