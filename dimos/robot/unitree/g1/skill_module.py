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

from collections.abc import AsyncIterator, Callable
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
        self._revision = "rev-0"
        self._revision_seq = 0
        self._current: ActionResult | None = None
        self._state = "idle"
        self._detail = "Waiting for body state"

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
            self._revision_seq += 1
            self._revision = f"rev-{self._revision_seq}"
            return self._revision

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

    async def handle_body_state(self, msg: BodyState) -> None:
        target: BodyTarget | None = None
        with self._lock:
            self._body_state = msg
            if self._executor.active and self._policy is not None:
                proprio = observe_proprioception(
                    self._kinematics, msg, (self._hands[0], self._hands[1])
                )
                target = self._executor.step(
                    msg, proprio, self._policy, sensors=self._sensor_packet()
                )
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
                        self._state = "idle"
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
            elif self._state == "idle":
                self._detail = msg.blocking_reason or "Ready"
        if target is not None:
            self.body_target.publish(target)

    @rpc
    def action_context(self) -> ActionContext:
        with self._lock:
            return ActionContext(
                revision=self._revision,
                frame_id=self.config.frame_id,
                source="g1_skills",
                candidate_name=self.config.candidate_name,
                candidate_sha256=self.config.candidate_sha256,
                state=self._state,
                detail=self._detail,
                offers=self._offers,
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
            if verb not in ("pick", "place", "carry"):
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
            goal = SkillGoal(
                verb=typed_verb,
                target_id=req.target,
                hand=hand,
                target_pos_pelvis=target_pos,
                metadata=meta,
            )
            execution_id = f"{typed_verb}-{uuid.uuid4().hex[:10]}"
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
            self._state = "idle"
            self._detail = "Cancelled"
            self._current = ActionResult(
                id=action_id,
                action=self._current.action,
                state="cancelled",
                phase="cancelled",
                detail="Operator cancelled skill",
            )
            result = self._current
        if target is not None:
            self.body_target.publish(target)
        return result
