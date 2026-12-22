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
from concurrent.futures import Future, ThreadPoolExecutor
import importlib
import json
from pathlib import Path
import threading
from typing import Any, ClassVar, Protocol
import uuid

import numpy as np

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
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
from dimos.sim2.state import body_rows
from dimos.spec.actions import Action, ActionContext, ActionOffer, ActionResult
from dimos.spec.utils import Spec
from dimos.utils.generic import high_rate_worker_gc

PolicyFactory = Callable[[SkillVerb], SkillPolicy]


class SimulatedSceneResetSpec(Spec, Protocol):
    """Optional SimModule RPC subset for resetting free scene objects in simulation."""

    def inspect(self) -> WorldState: ...
    def place(self, body_id: str, pose: tuple[float, ...]) -> WorldState: ...


class G1SkillModuleConfig(ModuleConfig):
    """Configuration for the generic continuous G1 skill module."""

    frame_id: str = "base_link"
    candidate_name: str | None = None
    candidate_sha256: str | None = None
    skills_manifest: Path | None = None
    # Lead time (50 Hz ticks) for overlapping neural-net chunk inference with active
    # segment interpolation so BodyTarget streams at 50 Hz with zero dead-air freezes.
    prefetch_ticks: int = 4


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
    _simulation: SimulatedSceneResetSpec | None = None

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
        self._captured_scene_poses: dict[str, tuple[float, ...]] = {}
        self._scene_pose_captured = False
        # Single worker thread keeps PyTorch/MPS policy inference off the asyncio loop
        # and avoids concurrent GPU/model calls while sensor callbacks stay responsive.
        self._infer_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="g1-skill-infer")
        self._policy_lock = threading.Lock()
        self._inferring_exec_id: str | None = None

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
        capture_task: asyncio.Task[None] | None = None
        with high_rate_worker_gc():
            if self._simulation is not None:
                capture_task = asyncio.create_task(self._capture_initial_scene_poses_when_ready())
            try:
                yield
            finally:
                if capture_task is not None:
                    capture_task.cancel()
                    try:
                        await capture_task
                    except asyncio.CancelledError:
                        pass

    async def _capture_initial_scene_poses_when_ready(self) -> None:
        """Wait until SimModule is running and snapshot pristine t=0 free-body poses once."""
        while not self._scene_pose_captured:
            captured = await asyncio.to_thread(self._capture_initial_scene_poses)
            if captured:
                return
            await asyncio.sleep(0.5)

    def _capture_initial_scene_poses(self) -> bool:
        """Snapshot initial 7-DoF poses of manifest-configured free objects once in simulation."""
        sim = self._simulation
        if sim is None:
            return False
        with self._lock:
            if self._scene_pose_captured:
                return True
            bodies: list[str] = []
            for override in self._goal_overrides.values():
                for body_id in override.get("scene_reset_bodies", ()):
                    name = str(body_id)
                    if name not in bodies:
                        bodies.append(name)
        if not bodies:
            with self._lock:
                self._scene_pose_captured = True
            return True
        try:
            world = sim.inspect()
        except Exception:
            return False
        rows = body_rows(world)
        index = {bid: i for i, bid in enumerate(world.body_ids)}
        captured: dict[str, tuple[float, ...]] = {}
        for bid in bodies:
            if bid in index:
                p = rows[index[bid], :7]
                captured[bid] = tuple(float(v) for v in p)
        with self._lock:
            self._captured_scene_poses.update(captured)
            self._scene_pose_captured = True
        return True

    def _place_scene_objects(
        self,
        bodies: tuple[str, ...] | list[str],
        explicit_poses: dict[str, list[float]] | None = None,
    ) -> list[str]:
        sim = self._simulation
        if sim is None:
            raise ValueError("Scene reset is only available in simulation")
        if not self._scene_pose_captured:
            self._capture_initial_scene_poses()
        with self._lock:
            pose_map: dict[str, tuple[float, ...]] = dict(self._captured_scene_poses)
        if explicit_poses:
            for bid, pose in explicit_poses.items():
                pose_map[str(bid)] = tuple(float(v) for v in pose)
        targets = list(bodies) if bodies else list(pose_map.keys())
        placed: list[str] = []
        for bid in targets:
            pose = pose_map.get(bid)
            if pose is None or len(pose) != 7:
                raise ValueError(f"No initial 7-DoF pose recorded for {bid!r}")
            sim.place(bid, pose)
            placed.append(bid)
        return placed

    @rpc
    def reset_scene(self, target: str = "scene_objects") -> dict[str, Any]:
        """Restore manifest-configured simulated objects to their initial (or target) poses."""
        with self._lock:
            bodies: list[str] = []
            explicit: dict[str, list[float]] = {}
            chosen = self._goal_overrides.get(("reset", target))
            overrides = [chosen] if chosen is not None else list(self._goal_overrides.values())
            for override in overrides:
                for bid in override.get("scene_reset_bodies", ()):
                    name = str(bid)
                    if name not in bodies:
                        bodies.append(name)
                for bid, pose in dict(override.get("scene_reset_poses", {})).items():
                    explicit[str(bid)] = list(pose)
        placed = self._place_scene_objects(bodies, explicit or None)
        with self._lock:
            if not self._executor.active:
                self._state = "idle"
                self._detail = "Scene reset"
                self._bump_revision()
        return {"placed": placed, "count": len(placed)}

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
        raw = np.asarray(msg.data)
        if msg.format == ImageFormat.DEPTH16:
            depth_m = raw.astype(np.float32) * np.float32(0.001)
        elif msg.format == ImageFormat.DEPTH:
            depth_m = raw.astype(np.float32, copy=False)
        else:
            raise ValueError(f"Expected metric depth (DEPTH or DEPTH16), got {msg.format}")
        with self._lock:
            self._head_depth = (msg.ts, depth_m)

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

    @staticmethod
    def _policy_will_infer(policy: SkillPolicy) -> bool:
        fn = getattr(policy, "will_infer", None)
        return bool(fn()) if callable(fn) else False

    @staticmethod
    def _policy_is_fast_buffered(policy: SkillPolicy) -> bool:
        fn = getattr(policy, "will_infer", None)
        return callable(fn) and not bool(fn())

    def _maybe_start_prefetch_locked(self, msg: BodyState, proprio: Any) -> None:
        """Overlap slow neural-net policy queries with ongoing 50 Hz segment interpolation."""
        if (
            self.config.prefetch_ticks <= 0
            or not self._executor.active
            or self._policy is None
            or self._inferring_exec_id is not None
        ):
            return
        rem = self._executor.ticks_until_query(msg)
        if rem is None or not (0 < rem <= self.config.prefetch_ticks):
            return
        if not self._policy_will_infer(self._policy):
            return
        exec_id = self._executor.execution_id
        assert exec_id is not None
        policy = self._policy
        sensors = self._sensor_packet()
        self._inferring_exec_id = exec_id

        def _invoke_policy() -> Any:
            with self._policy_lock:
                return policy.act(proprio, sensors=sensors)

        def _on_done(fut: Future[Any]) -> None:
            publish_target: BodyTarget | None = None
            if fut.cancelled():
                with self._lock:
                    if self._inferring_exec_id == exec_id:
                        self._inferring_exec_id = None
                return
            error = fut.exception()
            output = None if error is not None else fut.result()
            with self._lock:
                if self._inferring_exec_id == exec_id:
                    self._inferring_exec_id = None
                if not (
                    self._executor.active
                    and self._executor.execution_id == exec_id
                    and self._policy is policy
                ):
                    return
                if error is not None:
                    publish_target = self._executor.cancel(f"Skill policy error: {error}")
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
                    self._executor.enqueue(output)
                    # If the 10 Hz boundary arrived right before prefetch finished,
                    # step immediately rather than waiting for the next 50 Hz tick.
                    if (
                        self._body_state is not None
                        and self._executor._substep >= self._executor.stride
                    ):
                        latest_proprio = observe_proprioception(
                            self._kinematics,
                            self._body_state,
                            (self._hands[0], self._hands[1]),
                        )
                        publish_target = self._step_executor_locked(
                            self._body_state, latest_proprio
                        )
            if publish_target is not None:
                self.body_target.publish(publish_target)

        try:
            fut = self._infer_pool.submit(_invoke_policy)
            fut.add_done_callback(_on_done)
        except RuntimeError:
            self._inferring_exec_id = None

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
                    if self._inferring_exec_id is None:
                        exec_id = self._executor.execution_id
                        assert exec_id is not None
                        proprio = observe_proprioception(
                            self._kinematics, msg, (self._hands[0], self._hands[1])
                        )
                        if self._policy_is_fast_buffered(self._policy):
                            with self._policy_lock:
                                output = self._policy.act(proprio, sensors=self._sensor_packet())
                            self._executor.enqueue(output)
                            target = self._step_executor_locked(msg, proprio)
                            self._maybe_start_prefetch_locked(msg, proprio)
                        else:
                            infer_request = (
                                exec_id,
                                self._policy,
                                proprio,
                                self._sensor_packet(),
                            )
                            self._inferring_exec_id = exec_id
                else:
                    proprio = observe_proprioception(
                        self._kinematics, msg, (self._hands[0], self._hands[1])
                    )
                    target = self._step_executor_locked(msg, proprio)
                    self._maybe_start_prefetch_locked(msg, proprio)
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
                    if self._inferring_exec_id == exec_id:
                        self._inferring_exec_id = None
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
                    if self._inferring_exec_id == exec_id:
                        self._inferring_exec_id = None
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
                        self._maybe_start_prefetch_locked(latest_msg, latest_proprio)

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
                override = self._goal_overrides.get((offer.verb, offer.target), {})
                has_scene_reset = bool(
                    override.get("scene_reset_bodies") or override.get("scene_reset_poses")
                )
                reason = offer.reason or blocking
                if reason is None and has_scene_reset and self._simulation is None:
                    reason = "Scene reset is only available in simulation"
                if reason is None and not cameras_ready:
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
        scene_bodies: list[str] = []
        scene_poses: dict[str, list[float]] | None = None
        with self._lock:
            ctx = self.action_context()
            offer = ctx.resolve(req, revision)
            override = self._goal_overrides.get((req.verb, req.target), {})
            scene_bodies = [str(b) for b in override.get("scene_reset_bodies", ())]
            raw_poses = override.get("scene_reset_poses")
            scene_poses = dict(raw_poses) if raw_poses else None

        if scene_bodies or scene_poses:
            self._place_scene_objects(scene_bodies, scene_poses)
        elif self._simulation is not None and not self._scene_pose_captured:
            # Ensure pristine initial poses are captured before the first skill moves objects.
            self._capture_initial_scene_poses()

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
            self._inferring_exec_id = None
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
            self._inferring_exec_id = None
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
