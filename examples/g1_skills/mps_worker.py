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

"""Fresh-exec inference worker for running PyTorch MPS ACT policies out of DimOS forkserver workers.

DimOS ``PythonWorker`` processes are forked from a ``multiprocessing.forkserver`` process. On macOS,
Apple's ``MTLCompilerService`` XPC connection cannot survive ``fork()``, so initializing PyTorch MPS
inside a forkserver worker aborts with ``XPC_ERROR_CONNECTION_INVALID``. Spawning a dedicated child
via ``subprocess.Popen`` (``fork`` + ``exec``) gives PyTorch a clean Mach/XPC session so all ACT
vision backbones and Transformers run natively on the Apple Silicon Metal GPU with zero CPU contention.
"""

from __future__ import annotations

import atexit
from collections.abc import Callable
import os
from pathlib import Path
import pickle
import signal
import socket
import struct
import subprocess
import sys
import threading
import traceback
from typing import Any

import numpy as np

from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillPolicy,
    SkillProprioception,
    SkillSensorPacket,
    SkillVerb,
)

_HEADER = struct.Struct("!Q")


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            if not buf:
                return None
            raise EOFError("Truncated frame on inference worker socket")
        buf.extend(chunk)
    return bytes(buf)


def _send_obj(sock: socket.socket, obj: Any) -> None:
    payload = pickle.dumps(obj, protocol=pickle.HIGHEST_PROTOCOL)
    sock.sendall(_HEADER.pack(len(payload)))
    sock.sendall(payload)


def _recv_obj(sock: socket.socket) -> Any:
    header = _recv_exact(sock, _HEADER.size)
    if header is None:
        return None
    (size,) = _HEADER.unpack(header)
    payload = _recv_exact(sock, size)
    if payload is None:
        raise EOFError("Truncated payload on inference worker socket")
    return pickle.loads(payload)


def _warmup_policy(policy: Any, verb: SkillVerb, *, subskill: str | None = None) -> None:
    w, h = policy.config.image_size
    dummy_proprio = SkillProprioception(
        ts=0.0,
        encoder_q=np.zeros(29, dtype=np.float64),
        wrists=np.zeros((2, 3), dtype=np.float64),
        wrist_quat=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]], dtype=np.float64),
        grips=np.zeros((2, 3), dtype=np.float64),
        openings=(1.0, 1.0),
        finger_shaft_rad=(5.4, 5.4),
        finger_effort=(0.0, 0.0),
        torso_pitch=0.0,
        pelvis_quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
        pelvis_pos=np.array([0.828, 0.520, 0.775], dtype=np.float64),
    )
    dummy_sensors = SkillSensorPacket(
        head_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        head_depth=np.ones((h, w), dtype=np.float32),
        head_ts=0.0,
        left_wrist_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        left_wrist_ts=0.0,
        right_wrist_rgb=np.zeros((h, w, 3), dtype=np.uint8),
        right_wrist_ts=0.0,
    )
    meta: dict[str, Any] = {"slot_idx": 0}
    if subskill is not None:
        meta["subskill"] = subskill
        if subskill == "set_down_tote":
            meta["goal_xy_m"] = [1.253, 0.520]
            meta["dest_height_m"] = 0.777
    dummy_goal = SkillGoal(
        verb=verb,
        target_id="warmup",
        hand=0 if verb in ("pick", "place") else None,
        metadata=meta,
    )
    policy.reset(dummy_goal, dummy_proprio)
    policy.act(dummy_proprio, sensors=dummy_sensors)
    if getattr(policy.device, "type", None) == "mps":
        import torch

        torch.mps.synchronize()


def _worker_main(fd: int) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    sock = socket.fromfd(fd, socket.AF_UNIX, socket.SOCK_STREAM)
    os.close(fd)
    policies: dict[str, Any] = {}
    try:
        while True:
            req = _recv_obj(sock)
            if req is None:
                break
            op = req[0]
            try:
                if op == "init":
                    _, cfg, warmup = req
                    import torch

                    from examples.g1_skills.act_policy import VisuomotorSkillPolicy

                    num_threads = int(cfg.get("num_threads", 1))
                    if num_threads >= 1:
                        torch.set_num_threads(num_threads)
                    device = str(cfg["device"])
                    k = float(cfg.get("temporal_ensemble_k", 0.0))
                    specs: list[tuple[str, str, int, SkillVerb]] = [
                        ("pick", cfg["pick_checkpoint"], int(cfg["pick_exec_horizon"]), "pick"),
                        ("place", cfg["place_checkpoint"], int(cfg["place_exec_horizon"]), "place"),
                    ]
                    if cfg.get("grasp_tote_checkpoint") and cfg.get("set_down_tote_checkpoint"):
                        specs.append(
                            (
                                "grasp_tote",
                                cfg["grasp_tote_checkpoint"],
                                int(cfg.get("grasp_tote_exec_horizon", 4)),
                                "carry",
                            )
                        )
                        specs.append(
                            (
                                "set_down_tote",
                                cfg["set_down_tote_checkpoint"],
                                int(cfg.get("set_down_tote_exec_horizon", 4)),
                                "carry",
                            )
                        )
                    elif cfg.get("carry_checkpoint"):
                        specs.append(
                            ("carry", cfg["carry_checkpoint"], int(cfg["carry_exec_horizon"]), "carry")
                        )
                    policies.clear()
                    for key, ckpt_path, eh, warmup_verb in specs:
                        pol = VisuomotorSkillPolicy.from_checkpoint(
                            Path(str(ckpt_path)),
                            device=device,
                            temporal_ensemble_k=k,
                            exec_horizon=eh,
                        )
                        if warmup:
                            sub = key if key in ("grasp_tote", "set_down_tote") else None
                            _warmup_policy(pol, warmup_verb, subskill=sub)
                        policies[key] = pol
                    _send_obj(sock, ("ok", {v: p.will_infer() for v, p in policies.items()}))
                elif op == "reset":
                    _, verb, goal, proprio = req
                    pol = policies[verb]
                    pol.reset(goal, proprio)
                    _send_obj(sock, ("ok", bool(pol.will_infer())))
                elif op == "act":
                    _, verb, proprio, sensors = req
                    pol = policies[verb]
                    action = pol.act(proprio, sensors=sensors)
                    _send_obj(sock, ("ok", (action, bool(pol.will_infer()))))
                elif op == "close":
                    _send_obj(sock, ("ok", True))
                    break
                else:
                    _send_obj(sock, ("err", f"Unknown op: {op!r}"))
            except Exception:
                _send_obj(sock, ("err", traceback.format_exc()))
    finally:
        sock.close()


class _SpawnedSkillPolicyProxy:
    """``SkillPolicy`` facade forwarding ``reset``/``act`` to a fresh-exec MPS worker."""

    def __init__(self, client: SpawnedACTPolicyClient, verb: str) -> None:
        self._client = client
        self._verb = verb
        self._next_will_infer = True

    def will_infer(self) -> bool:
        return self._next_will_infer

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self._next_will_infer = bool(self._client._call(("reset", self._verb, goal, proprio)))

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: Any = None,
    ) -> SkillAction:
        _ = privileged
        # Skip transferring camera frames on buffered receding-horizon ticks that only record proprio.
        wire_sensors = sensors if self._next_will_infer else None
        action, next_will_infer = self._client._call(("act", self._verb, proprio, wire_sensors))
        self._next_will_infer = bool(next_will_infer)
        return action  # type: ignore[no-any-return]


class SpawnedACTPolicyClient:
    """Owns one fresh-exec subprocess running all ACT checkpoints (e.g., on Apple Metal MPS)."""

    def __init__(
        self,
        *,
        pick_checkpoint: Path,
        place_checkpoint: Path,
        carry_checkpoint: Path | None = None,
        grasp_tote_checkpoint: Path | None = None,
        set_down_tote_checkpoint: Path | None = None,
        device: str = "mps",
        num_threads: int = 1,
        pick_exec_horizon: int = 4,
        place_exec_horizon: int = 2,
        carry_exec_horizon: int = 8,
        grasp_tote_exec_horizon: int = 4,
        set_down_tote_exec_horizon: int = 4,
        temporal_ensemble_k: float = 0.0,
        warmup: bool = True,
    ) -> None:
        self._lock = threading.Lock()
        self._closed = False
        self._has_decomposed_carry = bool(
            grasp_tote_checkpoint is not None and set_down_tote_checkpoint is not None
        )
        parent_sock, child_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        child_fd = child_sock.fileno()
        os.set_inheritable(child_fd, True)
        self._sock: socket.socket | None = parent_sock
        try:
            self._proc = subprocess.Popen(
                [sys.executable, "-m", "examples.g1_skills.mps_worker", str(child_fd)],
                pass_fds=(child_fd,),
                close_fds=True,
            )
        finally:
            child_sock.close()

        atexit.register(self.close)
        cfg = {
            "pick_checkpoint": str(pick_checkpoint),
            "place_checkpoint": str(place_checkpoint),
            "carry_checkpoint": None if carry_checkpoint is None else str(carry_checkpoint),
            "grasp_tote_checkpoint": (
                None if grasp_tote_checkpoint is None else str(grasp_tote_checkpoint)
            ),
            "set_down_tote_checkpoint": (
                None if set_down_tote_checkpoint is None else str(set_down_tote_checkpoint)
            ),
            "device": str(device),
            "num_threads": int(num_threads),
            "pick_exec_horizon": int(pick_exec_horizon),
            "place_exec_horizon": int(place_exec_horizon),
            "carry_exec_horizon": int(carry_exec_horizon),
            "grasp_tote_exec_horizon": int(grasp_tote_exec_horizon),
            "set_down_tote_exec_horizon": int(set_down_tote_exec_horizon),
            "temporal_ensemble_k": float(temporal_ensemble_k),
        }
        try:
            self._call(("init", cfg, bool(warmup)))
        except Exception:
            self.close()
            raise

    def _call(self, req: tuple[Any, ...]) -> Any:
        with self._lock:
            if self._closed or self._sock is None:
                raise RuntimeError("Spawned ACT inference worker is closed")
            _send_obj(self._sock, req)
            reply = _recv_obj(self._sock)
            if reply is None:
                rc = self._proc.poll()
                raise RuntimeError(f"Spawned ACT inference worker exited unexpectedly (rc={rc})")
            status, payload = reply
            if status != "ok":
                raise RuntimeError(f"Spawned ACT inference worker error:\n{payload}")
            return payload

    def policy_for(self, verb: str) -> _SpawnedSkillPolicyProxy:
        return _SpawnedSkillPolicyProxy(self, verb)

    def make_factory(self, ready_factory: Callable[[], SkillPolicy]) -> Callable[[SkillVerb], SkillPolicy]:
        proxies: dict[SkillVerb, SkillPolicy] = {
            "pick": self.policy_for("pick"),
            "place": self.policy_for("place"),
        }
        if self._has_decomposed_carry:
            from examples.g1_skills.tote_skills import (
                ComposedDeliverTotePolicy,
                WalkWithToteConfig,
                WalkWithTotePolicy,
            )

            proxies["carry"] = ComposedDeliverTotePolicy(
                self.policy_for("grasp_tote"),
                WalkWithTotePolicy(WalkWithToteConfig()),
                self.policy_for("set_down_tote"),
            )
        else:
            proxies["carry"] = self.policy_for("carry")

        def _factory(verb: SkillVerb) -> SkillPolicy:
            if verb == "reset":
                return ready_factory()
            if verb not in proxies:
                raise ValueError(f"Unsupported skill verb: {verb}")
            return proxies[verb]

        # Keep strong reference to client so it lives as long as the factory.
        _factory._mps_client = self  # type: ignore[attr-defined]
        return _factory

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            sock = self._sock
            self._sock = None
        if sock is not None:
            try:
                _send_obj(sock, ("close",))
                _recv_obj(sock)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass
        if self._proc.poll() is None:
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.terminate()
                try:
                    self._proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    self._proc.kill()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("Usage: python -m examples.g1_skills.mps_worker <socket_fd>")
    _worker_main(int(sys.argv[1]))
