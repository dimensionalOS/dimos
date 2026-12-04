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

"""Connection-owned policy tracking for joint and Cartesian references."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import field
from hashlib import sha256
from pathlib import Path
import threading
import time
from typing import TYPE_CHECKING

import numpy as np
from pydantic import ConfigDict
from pydantic.dataclasses import dataclass as pydantic_dataclass

from dimos.utils.data import resolve_model_uri
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from numpy.typing import NDArray

logger = setup_logger()
Vector = tuple[float, ...]
Bounds = tuple[tuple[float, float], ...]
Actor = Callable[["NDArray[np.float32]"], "NDArray[np.float32]"]


def bounded(q: Vector, bounds: Bounds, *, tolerance: float = 0.0) -> bool:
    return len(q) == len(bounds) and all(
        lo - tolerance <= value <= hi + tolerance for value, (lo, hi) in zip(q, bounds, strict=True)
    )


@pydantic_dataclass(frozen=True, slots=True, config=ConfigDict(extra="forbid"))
class PolicyTrackerConfig:
    dof: int
    history_len: int
    period: float
    joint_bounds: Bounds
    fk: Callable[[Vector], Vector]
    model_uri: str | Path
    expected_sha256: str | None = None
    measured_limit_tolerance: float = 0.05
    q_des_limit_tolerance: float = 0.5

    def __post_init__(self) -> None:
        if (
            self.dof <= 0
            or self.history_len <= 0
            or not np.isfinite(self.period)
            or self.period <= 0
        ):
            raise ValueError("tracker needs positive DOF, history length, and finite period")
        if len(self.joint_bounds) != self.dof or any(
            not np.isfinite((lo, hi)).all() or lo >= hi for lo, hi in self.joint_bounds
        ):
            raise ValueError("tracker needs finite ordered bounds for each joint")
        if any(
            not np.isfinite(x) or x < 0
            for x in (self.measured_limit_tolerance, self.q_des_limit_tolerance)
        ):
            raise ValueError("tracker needs finite nonnegative limit tolerances")

    @property
    def history_width(self) -> int:
        return 3 * self.dof + 1

    @property
    def observation_width(self) -> int:
        return self.history_len * self.history_width + 7 + self.dof + 1


def load_actor(config: PolicyTrackerConfig) -> Actor:
    """Resolve the model and require the tracker ABI on CPU before enabling control."""
    path = resolve_model_uri(config.model_uri, sha256=config.expected_sha256)
    import onnxruntime as ort

    content = path.read_bytes()
    # Check the exact bytes given to ORT, even if a local path was replaced after resolution.
    if (
        config.expected_sha256 is not None
        and sha256(content).hexdigest() != config.expected_sha256.lower()
    ):
        raise ValueError(f"Model digest mismatch for {path}")
    options = ort.SessionOptions()
    options.intra_op_num_threads = options.inter_op_num_threads = 1
    session = ort.InferenceSession(
        content, sess_options=options, providers=["CPUExecutionProvider"]
    )
    for nodes, name, width in (
        (session.get_inputs(), "obs", config.observation_width),
        (session.get_outputs(), "q_des", config.dof),
    ):
        if len(nodes) != 1 or (nodes[0].name, nodes[0].type, nodes[0].shape) != (
            name,
            "tensor(float)",
            [1, width],
        ):
            raise ValueError(f"Unexpected policy {name} ABI")

    def infer(obs: NDArray[np.float32]) -> NDArray[np.float32]:
        result = session.run(["q_des"], {"obs": obs})[0]
        if not isinstance(result, np.ndarray) or result.dtype != np.dtype(np.float32):
            raise ValueError("Expected the policy q_des output to be a float32 array")
        return result

    return infer


@pydantic_dataclass(frozen=True, slots=True, config=ConfigDict(extra="forbid"))
class Goal:
    session: str
    issued_at: float
    deadline: float
    target: Vector
    # By default the authority session is also the actor history session.
    history_session: str | None = field(default=None, kw_only=True)


@pydantic_dataclass(frozen=True, slots=True)
class PoseGoal(Goal):
    """Base-relative TCP XYZ + WXYZ."""


@pydantic_dataclass(frozen=True, slots=True)
class PositionGoal(Goal):
    """Base-frame arm_tcp XYZ with the grip anchor orientation for conditioning."""


@pydantic_dataclass(frozen=True, slots=True)
class JointGoal(Goal):
    """Full reference in policy joint order."""


@pydantic_dataclass(frozen=True, slots=True, config=ConfigDict(extra="forbid"))
class ArmSample:
    """Host SDK poll; not a hardware acquisition timestamp or motor receipt."""

    at: float
    q: Vector
    dq: Vector


def validate_pose_target(target: Vector) -> None:
    if len(target) != 7 or not np.isfinite(target).all():
        raise ValueError("invalid Cartesian target")
    if not np.isclose(np.linalg.norm(target[3:]), 1.0, rtol=0.0, atol=1e-5):
        raise ValueError("invalid Cartesian quaternion")


class PolicyTracker:
    """Latest-value mailbox; inference runs outside the caller's device lock.

    Observations are oldest-first [q, dq, previous issued q_des, valid] rows,
    followed by TCP XYZ+WXYZ, reference joints, and mode (pose/position/joint).
    History advances only when the caller accepts the command.
    """

    def __init__(
        self,
        config: PolicyTrackerConfig,
        prepare: Callable[[Goal], ArmSample | None],
        submit: Callable[[Goal, ArmSample, Vector], bool],
        fail: Callable[[Goal], None],
        *,
        actor: Actor | None = None,
    ) -> None:
        self.config = config
        self._actor = actor if actor is not None else load_actor(config)
        self._prepare, self._submit, self._fail = prepare, submit, fail
        self._condition = threading.Condition()
        self._pending: Goal | None = None
        self._closed = False
        self._history_session: str | None = None
        self._history = np.empty((config.history_len, config.history_width), dtype=np.float32)
        self._previous: Vector | None = None
        self._thread = threading.Thread(target=self._run, name="policy-tracker", daemon=True)
        self._thread.start()

    def offer(self, goal: Goal) -> None:
        with self._condition:
            if not self._closed:
                self._pending = goal
                self._condition.notify()

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._pending = None
            self._condition.notify()
        self._thread.join(timeout=2.0)
        if self._thread.is_alive():
            raise RuntimeError("policy tracker worker did not exit; authority remains revoked")

    def _run(self) -> None:
        next_tick = 0.0
        while True:
            with self._condition:
                while not self._closed:
                    remaining = next_tick - time.monotonic()
                    if self._pending is not None and remaining <= 0:
                        goal, self._pending = self._pending, None
                        break
                    self._condition.wait(remaining if remaining > 0 else None)
                else:
                    return
            next_tick = time.monotonic() + self.config.period
            try:
                self._step(goal)
            except Exception:
                logger.exception("Policy tracker tick failed")
                self._fail(goal)

    def _step(self, goal: Goal) -> None:
        sample = self._prepare(goal)
        if sample is None:
            return
        cfg = self.config
        q, dq = sample.q, sample.dq
        if (
            not bounded(q, cfg.joint_bounds, tolerance=cfg.measured_limit_tolerance)
            or len(dq) != cfg.dof
            or not np.isfinite(dq).all()
        ):
            raise ValueError("invalid policy feedback")
        if isinstance(goal, JointGoal):
            if not bounded(goal.target, cfg.joint_bounds):
                raise ValueError("out-of-range planned reference")
            tcp, ref, mode = cfg.fk(goal.target), goal.target, 2
        else:
            tcp, ref, mode = goal.target, (0.0,) * cfg.dof, int(isinstance(goal, PositionGoal))
        validate_pose_target(tcp)
        history_session = goal.history_session if goal.history_session is not None else goal.session
        if history_session == self._history_session and self._previous is not None:
            history = self._history.copy()
            history[:-1] = self._history[1:]
            history[-1] = (*q, *dq, *self._previous, 1.0)
        else:
            history = np.tile(
                np.asarray((*q, *dq, *q, 0.0), dtype=np.float32), (cfg.history_len, 1)
            )
            history[-1, -1] = 1.0
        obs = np.concatenate((history.ravel(), np.asarray((*tcp, *ref, mode), dtype=np.float32)))
        if not np.isfinite(obs).all():
            raise ValueError("non-finite actor input")
        output = self._actor(obs[None, :])
        if output.dtype != np.float32 or output.shape != (1, cfg.dof):
            raise ValueError("invalid q_des shape or dtype")
        q_des = tuple(output[0].tolist())
        if not bounded(q_des, cfg.joint_bounds, tolerance=cfg.q_des_limit_tolerance):
            raise ValueError(f"non-finite or out-of-range q_des: {q_des}")
        # The MIT PD setpoint can sit past a travel limit to generate torque.
        # Reject implausible outputs above, but submit and remember the raw setpoint.
        if self._submit(goal, sample, q_des):
            self._history_session, self._history, self._previous = history_session, history, q_des
