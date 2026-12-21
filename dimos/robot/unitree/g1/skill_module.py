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

"""Generic DimOS ActionProvider running 10 Hz continuous G1 skills on the SONIC blueprint."""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator, Callable
from concurrent.futures import ThreadPoolExecutor
import importlib
import json
from pathlib import Path
import threading
from typing import Any, ClassVar
import uuid

import numpy as np

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.skill_control import (
    ExecutorLimits,
    SkillChunkExecutor,
    SkillGoal,
    SkillPolicy,
    SkillSensorPacket,
    SkillVerb,
    observe_proprioception,
)
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult
from dimos.utils.generic import high_rate_worker_gc

PolicyFactory = Callable[[SkillVerb], SkillPolicy]


class G1SkillModuleConfig(ModuleConfig):
    """Configuration for the generic continuous G1 skill module."""

    frame_id: str = "base_link"
    candidate_name: str | None = None
    candidate_sha256: str | None = None
    skills_manifest: Path | None = None


def _resolve_factory(spec: str) -> Callable[[dict[str, Any]], PolicyFactory]:
    module_name, sep, attr_name = spec.partition(":")
    if not sep or not module_name or not attr_name:
        raise ValueError(f"Expected 'module:callable' factory path, got {spec!r}")
    module = importlib.import_module(module_name)
    loader = getattr(module, attr_name)
    if not callable(loader):
        raise TypeError(f"Manifest factory {spec!r} is not callable")
    return loader  # type: ignore[no-any-return]


class G1SkillModule(Module):
    """Contextual ActionProvider wiring 10 Hz continuous SkillPolicies directly to SonicDex1Task.

    Runs identically on MuJoCo Sim2 and real G1 hardware through the normal
    ``unitree_g1_sonic_wbc`` blueprint with zero task-specific packing logic.
    """

    dedicated_worker: ClassVar[bool] = True
    config: G1SkillModuleConfig

    body_state: In[BodyState]
    body_target: Out[BodyTarget]
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    color_image: In[Image]
    depth_image: In[Image]
    camera_info: In[CameraInfo]
    left_wrist_image: In[Image]
    right_wrist_image: In[Image]

    def __init__(
        self,
        *,
        policy_factory: PolicyFactory | None = None,
        limits: ExecutorLimits | None = None,
        **kwargs: Any,
    ) -> None:
        super().__init__(**kwargs)
        self._lock = threading.RLock()
        self._kinematics = KeypointKinematics()
        self._executor = SkillChunkExecutor(limits=limits or ExecutorLimits())
        self._policy_factory = policy_factory
        self._policy: SkillPolicy | None = None
        self._body_state: BodyState | None = None
        self._hands: list[JointState | None] = [None, None]
        self._head_rgb: tuple[float, np.ndarray[Any, Any]] | None = None
        self._head_depth: tuple[float, np.ndarray[Any, Any]] | None = None
        self._head_intrinsics: tuple[float, float, float, float] | None = None
        self._wrist_rgb: list[tuple[float, np.ndarray[Any, Any]] | None] = [None, None]
        self._offers: tuple[ActionOffer, ...] = ()
        self._goal_overrides: dict[tuple[str, str], dict[str, Any]] = {}
        self._frame_id: str = self.config.frame_id
        self._candidate_name: str | None = self.config.candidate_name
        self._candidate_sha256: str | None = self.config.candidate_sha256
        self._revision = "rev-0"
        self._revision_seq = 0
        self._current: ActionResult | None = None
        self._active_produces: str = "idle"
        self._active_max_ticks: int | None = None
        self._last_blocking_reason: str | None = None
        self._last_cameras_ready: bool = False
        self._state = "idle"
        self._detail = "Waiting for body state"
        # Single worker thread keeps PyTorch/MPS policy inference off the asyncio loop
        # and avoids concurrent GPU/model calls while sensor callbacks stay responsive.
        self._infer_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="g1-skill-infer")
        self._policy_lock = threading.Lock()
        self._inferring = False

    @rpc
    def stop(self) -> None:
        self._infer_pool.shutdown(wait=False, cancel_futures=True)
        super().stop()

    def _bump_revision(self) -> str:
        self._revision_seq += 1
        self._revision = f"rev-{self._revision_seq}"
        return self._revision

    @rpc
    def build(self) -> None:
        super().build()
        if self.config.skills_manifest is not None:
            self.load_skills_manifest(self.config.skills_manifest)

    def load_skills_manifest(self, path: Path) -> str:
        """Load a generic JSON manifest specifying policy factory, offers, and goal metadata."""
        manifest = json.loads(Path(path).read_bytes())
        if not isinstance(manifest, dict):
            raise ValueError("Skills manifest must be a JSON object")
        factory_spec = manifest.get("factory")
        factory = _resolve_factory(str(factory_spec))(manifest) if factory_spec else None
        offers = tuple(ActionOffer.model_validate(item) for item in manifest.get("offers", ()))
        overrides: dict[tuple[str, str], dict[str, Any]] = {}
        for raw_key, value in dict(manifest.get("goal_overrides", {})).items():
            verb, sep, target = str(raw_key).partition(":")
            if not sep:
                raise ValueError(f"goal_overrides key must be 'verb:target', got {raw_key!r}")
            overrides[(verb, target)] = dict(value)
        with self._lock:
            if factory is not None:
                self._policy_factory = factory
            if manifest.get("frame_id"):
                self._frame_id = str(manifest["frame_id"])
            if manifest.get("candidate_name") is not None:
                self._candidate_name = str(manifest["candidate_name"])
            if manifest.get("candidate_sha256") is not None:
                self._candidate_sha256 = str(manifest["candidate_sha256"])
            self._offers = offers
            self._goal_overrides = overrides
            return self._bump_revision()

    def set_policy_factory(self, factory: PolicyFactory) -> None:
        with self._lock:
            self._policy_factory = factory

    def set_offers(
        self,
        offers: tuple[ActionOffer, ...],
        *,
        goal_overrides: dict[tuple[str, str], dict[str, Any]] | None = None,
    ) -> str:
        with self._lock:
            self._offers = offers
            self._goal_overrides = {
                (str(k[0]), str(k[1])): dict(v) for k, v in (goal_overrides or {}).items()
            }
            return self._bump_revision()

    async def main(self) -> AsyncIterator[None]:
        with high_rate_worker_gc():
            yield

    def _sensor_packet(self) -> SkillSensorPacket:
        head_ts = None
        if self._head_rgb is not None and self._head_depth is not None:
            head_ts = min(self._head_rgb[0], self._head_depth[0])
        elif self._head_rgb is not None:
            head_ts = self._head_rgb[0]
        elif self._head_depth is not None:
            head_ts = self._head_depth[0]
        return SkillSensorPacket(
            head_rgb=None if self._head_rgb is None else self._head_rgb[1],
            head_depth=None if self._head_depth is None else self._head_depth[1],
            head_ts=head_ts,
            head_intrinsics=self._head_intrinsics,
            left_wrist_rgb=None if self._wrist_rgb[0] is None else self._wrist_rgb[0][1],
            left_wrist_ts=None if self._wrist_rgb[0] is None else self._wrist_rgb[0][0],
            right_wrist_rgb=None if self._wrist_rgb[1] is None else self._wrist_rgb[1][1],
            right_wrist_ts=None if self._wrist_rgb[1] is None else self._wrist_rgb[1][0],
        )

    async def handle_left_motor_state(self, msg: JointState) -> None:
        with self._lock:
            self._hands[0] = msg

    async def handle_right_motor_state(self, msg: JointState) -> None:
        with self._lock:
            self._hands[1] = msg

    async def handle_color_image(self, msg: Image) -> None:
        with self._lock:
            self._head_rgb = (msg.ts, msg.to_rgb().data)

    async def handle_depth_image(self, msg: Image) -> None:
        with self._lock:
            self._head_depth = (msg.ts, np.asarray(msg.data, dtype=np.float32))

    async def handle_camera_info(self, msg: CameraInfo) -> None:
        with self._lock:
            k = msg.K
            self._head_intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    async def handle_left_wrist_image(self, msg: Image) -> None:
        with self._lock:
            self._wrist_rgb[0] = (msg.ts, msg.to_rgb().data)

    async def handle_right_wrist_image(self, msg: Image) -> None:
        with self._lock:
            self._wrist_rgb[1] = (msg.ts, msg.to_rgb().data)

    def _cameras_ready(self) -> bool:
        return (
            self._head_rgb is not None
            and self._head_depth is not None
            and self._wrist_rgb[0] is not None
            and self._wrist_rgb[1] is not None
        )

    async def handle_body_state(self, msg: BodyState) -> None:
        target: BodyTarget | None = None
        infer_request: tuple[str, SkillPolicy, Any, SkillSensorPacket] | None = None
        with self._lock:
            self._body_state = msg
            cameras_ready = self._cameras_ready()
            if msg.blocking_reason != self._last_blocking_reason or (
                cameras_ready != self._last_cameras_ready
            ):
                self._last_blocking_reason = msg.blocking_reason
                self._last_cameras_ready = cameras_ready
                self._bump_revision()

            if self._executor.active and self._policy is not None:
                if (
                    self._active_max_ticks is not None
                    and self._executor.tick_count >= self._active_max_ticks
                ):
                    target = self._executor.cancel("Skill time limit reached")
                    self._policy = None
                    if self._current is not None:
                        self._current = ActionResult(
                            id=self._current.id,
                            action=self._current.action,
                            state="failed",
                            phase="timeout",
                            detail="Skill time limit reached",
                        )
                    self._state = "idle"
                    self._detail = "Skill time limit reached"
                    self._bump_revision()
                elif self._executor.needs_policy_query(msg):
                    if not self._inferring:
                        exec_id = self._executor.execution_id
                        assert exec_id is not None
                        proprio = observe_proprioception(
                            self._kinematics, msg, (self._hands[0], self._hands[1])
                        )
                        infer_request = (exec_id, self._policy, proprio, self._sensor_packet())
                        self._inferring = True
                elif not self._inferring:
                    proprio = observe_proprioception(
                        self._kinematics, msg, (self._hands[0], self._hands[1])
                    )
                    target = self._step_executor_locked(msg, proprio)
            elif self._current is None or self._current.state != "running":
                self._detail = msg.blocking_reason or "Ready"

        if infer_request is not None:
            exec_id, policy, proprio, sensors = infer_request

            def _invoke_policy() -> Any:
                with self._policy_lock:
                    return policy.act(proprio, sensors=sensors)

            try:
                loop = asyncio.get_running_loop()
                output = await loop.run_in_executor(self._infer_pool, _invoke_policy)
            except Exception as error:
                with self._lock:
                    self._inferring = False
                    if self._executor.active and self._executor.execution_id == exec_id:
                        target = self._executor.cancel(f"Skill policy error: {error}")
                        self._policy = None
                        if self._current is not None:
                            self._current = ActionResult(
                                id=self._current.id,
                                action=self._current.action,
                                state="failed",
                                phase="error",
                                detail=f"Skill policy error: {error}",
                            )
                        self._state = "idle"
                        self._detail = f"Skill policy error: {error}"
                        self._bump_revision()
            else:
                with self._lock:
                    self._inferring = False
                    if (
                        self._executor.active
                        and self._executor.execution_id == exec_id
                        and self._policy is policy
                        and self._body_state is not None
                    ):
                        self._executor.enqueue(output)
                        latest_msg = self._body_state
                        latest_proprio = observe_proprioception(
                            self._kinematics, latest_msg, (self._hands[0], self._hands[1])
                        )
                        target = self._step_executor_locked(latest_msg, latest_proprio)

        if target is not None:
            self.body_target.publish(target)

    def _step_executor_locked(self, msg: BodyState, proprio: Any) -> BodyTarget | None:
        assert self._policy is not None
        target = self._executor.step(msg, proprio, self._policy, sensors=self._sensor_packet())
        if not self._executor.active and self._current is not None:
            self._policy = None
            if self._executor.done:
                self._current = ActionResult(
                    id=self._current.id,
                    action=self._current.action,
                    state="succeeded",
                    phase="done",
                    detail="Skill completed",
                )
                self._state = self._active_produces
                self._detail = "Ready"
            else:
                reason = self._executor.cancelled_reason or "Stopped"
                self._current = ActionResult(
                    id=self._current.id,
                    action=self._current.action,
                    state="cancelled",
                    phase="cancelled",
                    detail=reason,
                )
                self._state = "idle"
                self._detail = reason
            self._bump_revision()
        return target

    @rpc
    def action_context(self) -> ActionContext:
        with self._lock:
            blocking: str | None = None
            if self._body_state is None:
                blocking = "Waiting for G1 body state"
            elif self._body_state.blocking_reason is not None:
                blocking = self._body_state.blocking_reason
            elif self._policy_factory is None:
                blocking = "No skill policy is installed"

            cameras_ready = self._cameras_ready()
            effective_offers: list[ActionOffer] = []
            for offer in self._offers:
                reason = offer.reason or blocking
                if reason is None and not cameras_ready:
                    override = self._goal_overrides.get((offer.verb, offer.target), {})
                    if override.get("require_cameras", False):
                        reason = "Waiting for head and wrist cameras"
                effective_offers.append(
                    offer if reason == offer.reason else offer.model_copy(update={"reason": reason})
                )

            return ActionContext(
                revision=self._revision,
                frame_id=self._frame_id,
                source="g1_skills",
                candidate_name=self._candidate_name,
                candidate_sha256=self._candidate_sha256,
                state=self._state,
                detail=self._detail,
                offers=tuple(effective_offers),
                current=self._current,
            )

    @rpc
    def start_action(self, action: Action, revision: str) -> ActionResult:
        req = Action.model_validate(action)
        with self._lock:
            ctx = self.action_context()
            offer = ctx.resolve(req, revision)
            if self._body_state is None:
                raise ValueError("Waiting for G1 body state")
            if self._policy_factory is None:
                raise ValueError("No skill policy is installed")
            verb = req.verb
            if verb not in ("pick", "place", "carry", "reset"):
                raise ValueError(f"Unsupported skill verb: {verb}")
            typed_verb: SkillVerb = verb  # type: ignore[assignment]
            policy = self._policy_factory(typed_verb)
            proprio = observe_proprioception(
                self._kinematics, self._body_state, (self._hands[0], self._hands[1])
            )
            target_pos = (
                np.asarray(offer.position, dtype=np.float64) if offer.position is not None else None
            )
            override = self._goal_overrides.get((req.verb, req.target), {})
            hand_raw = override.get("hand")
            hand = None if hand_raw is None else int(hand_raw)
            meta = dict(override.get("metadata", {}))
            max_sec_raw = override.get("max_seconds")
            self._active_max_ticks = (
                max(1, round(float(max_sec_raw) * 50.0)) if max_sec_raw is not None else None
            )
            self._active_produces = offer.produces
            goal = SkillGoal(
                verb=typed_verb,
                target_id=req.target,
                hand=hand,
                target_pos_pelvis=target_pos,
                metadata=meta,
            )
            execution_id = f"{typed_verb}-{uuid.uuid4().hex[:10]}"
            with self._policy_lock:
                policy.reset(goal, proprio)
            self._executor.start(execution_id, self._body_state, proprio)
            self._policy = policy
            self._state = f"running:{typed_verb}"
            self._detail = f"Running {typed_verb} on {req.target}"
            self._current = ActionResult(
                id=execution_id,
                action=req,
                state="running",
                phase=typed_verb,
                detail=self._detail,
            )
            return self._current

    @rpc
    def cancel_action(self, action_id: str) -> ActionResult:
        target: BodyTarget | None = None
        with self._lock:
            if self._current is None or self._current.id != action_id:
                raise ValueError(f"Unknown active action: {action_id}")
            target = self._executor.cancel("Operator cancelled skill")
            self._policy = None
            self._active_max_ticks = None
            self._state = "idle"
            self._detail = "Cancelled"
            self._current = ActionResult(
                id=action_id,
                action=self._current.action,
                state="cancelled",
                phase="cancelled",
                detail="Operator cancelled skill",
            )
            self._bump_revision()
            result = self._current
        if target is not None:
            self.body_target.publish(target)
        return result
