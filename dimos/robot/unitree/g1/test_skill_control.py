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

"""Unit and blueprint tests for the 10 Hz continuous G1 skill control seam."""

from __future__ import annotations

import asyncio
from collections.abc import Sequence
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.core.coordination.blueprints import config_defaults
from dimos.core.coordination.module_coordinator import resolve_module_refs
from dimos.core.tf_module import TfModule
from dimos.hardware.hardware_module import HardwareModule
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.skill_control import (
    ExecutorLimits,
    SkillAction,
    SkillChunkExecutor,
    SkillGoal,
    SkillProprioception,
    SkillSensorPacket,
    grip_to_wrist,
    observe_proprioception,
    wrist_to_grip,
)
from dimos.robot.unitree.g1.skill_module import G1SkillModule
from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.spec.actions import Action, ActionOffer


def _body_state(
    *,
    ts: float = 1.0,
    generation: int = 3,
    openings: tuple[float, float] = (1.0, 1.0),
    blocking_reason: str | None = None,
) -> BodyState:
    zeros = np.zeros(29, dtype=np.float64)
    return BodyState(
        ts=ts,
        odom=None,
        encoder_q=zeros,
        default_q=zeros,
        planner_yaw_offset=0.0,
        openings=openings,
        blocking_reason=blocking_reason,
        generation=generation,
        cancelled_reason=None,
        previous_q=None,
    )


class _ScriptedPolicy:
    def __init__(self, chunks: Sequence[SkillAction | Sequence[SkillAction]]) -> None:
        self._chunks = list(chunks)
        self.reset_goal: SkillGoal | None = None
        self.calls: int = 0
        self.last_sensors: SkillSensorPacket | None = None

    def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
        self.reset_goal = goal
        self.calls = 0

    def act(
        self,
        proprio: SkillProprioception,
        *,
        sensors: SkillSensorPacket | None = None,
        privileged: object = None,
    ) -> SkillAction | Sequence[SkillAction]:
        self.last_sensors = sensors
        idx = min(self.calls, len(self._chunks) - 1)
        self.calls += 1
        return self._chunks[idx]


def test_wrist_grip_round_trip_under_arbitrary_rotations() -> None:
    rng = np.random.default_rng(7)
    wrists = rng.uniform(-0.4, 0.4, size=(2, 3))
    quats = Rotation.random(2, random_state=rng).as_quat(scalar_first=True)
    grips = wrist_to_grip(wrists, quats)
    recovered = grip_to_wrist(grips, quats)
    assert np.allclose(recovered, wrists, atol=1e-12)
    # Grip midpoint must sit exactly 0.154 m along each wrist's local +X axis.
    dists = np.linalg.norm(grips - wrists, axis=-1)
    assert np.allclose(dists, 0.154, atol=1e-12)

    action = SkillAction.from_grips(grips, quats, openings=(0.25, 0.85))
    assert np.allclose(action.wrists, wrists, atol=1e-12)
    assert action.openings == (0.25, 0.85)


def test_executor_interpolates_action_chunks_smoothly_across_full_opening_range() -> None:
    kin = KeypointKinematics()
    state = _body_state(openings=(1.0, 1.0))
    proprio = observe_proprioception(kin, state)
    executor = SkillChunkExecutor(stride=5, limits=ExecutorLimits(max_opening_rate_per_s=20.0))
    executor.start("exec-1", state, proprio)

    step1_wrists = proprio.wrists + np.array([[0.05, 0.0, 0.0], [0.0, 0.0, 0.0]])
    step2_wrists = proprio.wrists + np.array([[0.10, 0.0, 0.0], [0.0, -0.05, 0.0]])
    rot_left = (
        Rotation.from_euler("y", 0.3) * Rotation.from_quat(proprio.wrist_quat[0], scalar_first=True)
    ).as_quat(scalar_first=True)
    quats = np.vstack([rot_left, proprio.wrist_quat[1]])

    # Two-step action chunk covering full opening sweep [1.0 -> 0.5 -> 0.0].
    chunk = [
        SkillAction(wrists=step1_wrists, wrist_quat=quats, openings=(0.5, 1.0)),
        SkillAction(wrists=step2_wrists, wrist_quat=quats, openings=(0.0, 0.2), done=True),
    ]
    policy = _ScriptedPolicy([chunk])

    targets: list[BodyTarget] = []
    query_flags: list[bool] = []
    for tick in range(10):
        st = _body_state(ts=1.0 + 0.02 * tick)
        query_flags.append(executor.needs_policy_query(st))
        t = executor.step(st, proprio, policy)
        assert t is not None
        targets.append(t)

    # One policy call produced a 2-step chunk spanning 10 ticks at 50 Hz; needs_policy_query
    # was True strictly on tick 0 (when the chunk queue was empty) and False on ticks 1..9.
    assert query_flags == [True] + [False] * 9
    assert policy.calls == 1
    assert executor.decision_count == 1
    assert executor.tick_count == 10
    assert executor.done
    assert not executor.active
    assert all(t.running for t in targets[:-1])
    assert not targets[-1].running
    # Smooth linear progress at mid-chunk and exact arrival at chunk end.
    assert np.allclose(targets[4].wrists, step1_wrists, atol=1e-9)
    assert np.allclose(targets[9].wrists, step2_wrists, atol=1e-9)
    assert targets[4].openings == pytest.approx((0.5, 1.0))
    assert targets[9].openings == pytest.approx((0.0, 0.2))


def test_executor_respects_rate_limits_and_operator_preemption() -> None:
    kin = KeypointKinematics()
    state = _body_state(generation=5, openings=(1.0, 1.0))
    proprio = observe_proprioception(kin, state)
    executor = SkillChunkExecutor(
        stride=5,
        limits=ExecutorLimits(max_wrist_speed_mps=0.5, max_opening_rate_per_s=2.0),
    )
    executor.start("exec-2", state, proprio)

    far_wrists = proprio.wrists + np.array([[0.50, 0.0, 0.0], [0.0, 0.0, 0.0]])
    policy = _ScriptedPolicy(
        [SkillAction(wrists=far_wrists, wrist_quat=proprio.wrist_quat, openings=(0.0, 1.0))]
    )

    first = executor.step(state, proprio, policy)
    assert first is not None and first.wrists is not None
    # Single 20 ms tick must not exceed 0.5 m/s * 0.02 s = 0.01 m or 2.0 /s * 0.02 s = 0.04 opening.
    assert np.linalg.norm(first.wrists[0] - proprio.wrists[0]) == pytest.approx(0.01, abs=1e-9)
    assert first.openings[0] == pytest.approx(0.96, abs=1e-9)

    # Generation bump preempts immediately with no target published.
    preempted = executor.step(_body_state(generation=6), proprio, policy)
    assert preempted is None
    assert not executor.active
    assert not executor.done
    assert executor.cancelled_reason is not None


def test_executor_deadbands_subthreshold_drive_noise_while_preserving_real_drive() -> None:
    kin = KeypointKinematics()
    state = _body_state(generation=2, openings=(1.0, 1.0))
    proprio = observe_proprioception(kin, state)
    executor = SkillChunkExecutor(stride=1)
    executor.start("exec-deadband", state, proprio)

    tiny_noise = SkillAction(
        wrists=proprio.wrists,
        wrist_quat=proprio.wrist_quat,
        openings=(1.0, 1.0),
        drive=np.array([-2e-5, 4e-5, -3.5e-5]),
    )
    real_drive = SkillAction(
        wrists=proprio.wrists,
        wrist_quat=proprio.wrist_quat,
        openings=(1.0, 1.0),
        drive=np.array([0.25, -0.05, 0.30]),
    )
    policy = _ScriptedPolicy([tiny_noise, real_drive])

    t0 = executor.step(state, proprio, policy)
    assert t0 is not None
    assert tuple(t0.drive.tolist()) == (0.0, 0.0, 0.0)

    t1 = executor.step(_body_state(ts=1.02, generation=2), proprio, policy)
    assert t1 is not None
    assert np.allclose(t1.drive, [0.25, -0.05, 0.30])


def test_skill_module_action_lifecycle_and_sensors() -> None:
    module = G1SkillModule(rpc_transport=_MemoryRPC)
    published: list[BodyTarget] = []
    module.set_transport("body_target", LocalTransport())
    module.body_target.subscribe(published.append)
    try:
        state = _body_state(ts=2.0, generation=1, openings=(1.0, 1.0))
        kin = KeypointKinematics()
        proprio = observe_proprioception(kin, state)
        goal_action = SkillAction(
            wrists=proprio.wrists + np.array([[0.02, 0.0, 0.0], [0.0, 0.0, 0.0]]),
            wrist_quat=proprio.wrist_quat,
            openings=(0.1, 1.0),
            done=True,
        )
        created_policies: list[_ScriptedPolicy] = []

        def factory(verb: str) -> _ScriptedPolicy:
            assert verb in ("pick", "reset")
            p = _ScriptedPolicy([goal_action])
            created_policies.append(p)
            return p

        module.set_policy_factory(factory)
        module.set_offers(
            (
                ActionOffer(
                    verb="pick",
                    target="bottle_01",
                    label="Pick bottle 1",
                    object_name="Bottle 1",
                    position=(0.4, 0.1, 0.0),
                    requires=("idle",),
                    produces="holding",
                ),
                ActionOffer(
                    verb="reset",
                    target="ready_stance",
                    label="Reset stance",
                    object_name="Ready stance",
                    requires=("holding", "idle"),
                    produces="idle",
                ),
            ),
            goal_overrides={
                ("pick", "bottle_01"): {"hand": 1, "metadata": {"slot_idx": 2}},
            },
        )

        # Unarmed state surfaces blocking_reason on every offer.
        asyncio.run(module.handle_body_state(_body_state(ts=1.8, blocking_reason="Activate SONIC")))
        unarmed_ctx = module.action_context()
        assert all(o.reason == "Activate SONIC" for o in unarmed_ctx.offers)

        # Deliver sensors + armed body state.
        rgb = Image(data=np.zeros((8, 10, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.9)
        depth = Image(data=np.ones((8, 10), dtype=np.float32), format=ImageFormat.DEPTH, ts=1.95)
        info = CameraInfo(K=[500.0, 0.0, 5.0, 0.0, 505.0, 4.0, 0.0, 0.0, 1.0])
        hand = JointState(name=["finger"], position=[0.42], effort=[-0.5], ts=1.99)
        asyncio.run(module.handle_color_image(rgb))
        asyncio.run(module.handle_depth_image(depth))
        asyncio.run(module.handle_camera_info(info))
        asyncio.run(module.handle_left_wrist_image(rgb))
        asyncio.run(module.handle_left_motor_state(hand))
        asyncio.run(module.handle_body_state(state))

        rev = module.action_context().revision
        result = module.start_action(Action(verb="pick", target="bottle_01"), rev)
        assert result.state == "running"
        assert len(created_policies) == 1
        assert created_policies[0].reset_goal is not None
        assert created_policies[0].reset_goal.target_id == "bottle_01"
        assert created_policies[0].reset_goal.hand == 1
        assert created_policies[0].reset_goal.metadata == {"slot_idx": 2}

        for i in range(5):
            asyncio.run(module.handle_body_state(_body_state(ts=2.02 + 0.02 * i, generation=1)))

        assert len(published) == 5
        assert not published[-1].running
        ctx = module.action_context()
        assert ctx.state == "holding"
        assert ctx.current is not None and ctx.current.state == "succeeded"
        sensors = created_policies[0].last_sensors
        assert sensors is not None
        assert sensors.head_rgb is not None and sensors.head_rgb.shape == (8, 10, 3)
        assert sensors.head_depth is not None and sensors.head_depth.shape == (8, 10)
        assert sensors.head_intrinsics == (500.0, 505.0, 5.0, 4.0)
        assert sensors.left_wrist_rgb is not None

        # Verify reset verb transitions back to idle and cancel_action publishes a release target.
        started = module.start_action(Action(verb="reset", target="ready_stance"), ctx.revision)
        cancelled = module.cancel_action(started.id)
        assert cancelled.state == "cancelled"
        assert module.action_context().state == "idle"
        assert not published[-1].running
        assert published[-1].cancelled_reason == "Operator cancelled skill"
    finally:
        module.stop()


def test_skill_module_scene_reset_captures_and_restores_sim_objects() -> None:
    from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
    from dimos.msgs.raw.sensor_msgs.JointState import JointState as RawJointState
    from dimos.msgs.raw.world_msgs.WorldState import WorldState

    placed: list[tuple[str, tuple[float, ...]]] = []

    class _FakeSim:
        def inspect(self) -> WorldState:
            # 2 bodies × 19 columns: [x, y, z, qx, qy, qz, qw, 12 zeros]
            vals = [
                -0.60,
                0.52,
                0.725,
                0.0,
                0.0,
                0.707,
                0.707,
                *([0.0] * 12),
                -0.55,
                0.30,
                0.725,
                0.0,
                0.0,
                0.0,
                1.0,
                *([0.0] * 12),
            ]
            return WorldState(
                header=SampleHeader(
                    clock_id="c", epoch=0, time_ns=0, source_id="s", sequence=0, frame_id="world"
                ),
                model_revision="r",
                body_ids_length=2,
                body_ids=["world/Tote", "world/Bottle"],
                body_values_length=len(vals),
                body_values=vals,
                joint_truth=RawJointState(),
            )

        def place(self, body_id: str, pose: tuple[float, ...]) -> WorldState:
            placed.append((body_id, pose))
            return self.inspect()

    module = G1SkillModule(rpc_transport=_MemoryRPC)
    module.set_transport("body_target", LocalTransport())
    module.set_policy_factory(
        lambda _verb: _ScriptedPolicy(
            [
                SkillAction(
                    wrists=np.zeros((2, 3)),
                    wrist_quat=np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (2, 1)),
                    openings=(1.0, 1.0),
                    done=True,
                )
            ]
        )
    )
    try:
        module.set_offers(
            (
                ActionOffer(
                    verb="reset",
                    target="scene_objects",
                    label="Reset scene",
                    object_name="Scene",
                    requires=("idle", "holding"),
                    produces="idle",
                ),
            ),
            goal_overrides={
                ("reset", "scene_objects"): {"scene_reset_bodies": ["world/Tote", "world/Bottle"]}
            },
        )
        asyncio.run(module.handle_body_state(_body_state(ts=1.0, generation=1)))
        # Without _simulation (real hardware), scene reset offer is clearly disabled.
        assert (
            module.action_context().offers[0].reason
            == "Scene reset is only available in simulation"
        )

        # With _simulation attached, reset_scene captures initial poses and calls place().
        module._simulation = _FakeSim()  # type: ignore[assignment]
        assert module.action_context().offers[0].reason is None
        res = module.reset_scene()
        assert res == {"placed": ["world/Tote", "world/Bottle"], "count": 2}
        assert [b for b, _ in placed] == ["world/Tote", "world/Bottle"]
        assert placed[0][1][:3] == pytest.approx((-0.60, 0.52, 0.725))
        assert placed[1][1][:3] == pytest.approx((-0.55, 0.30, 0.725))
    finally:
        module.stop()


def test_skill_module_prefetches_slow_policy_without_stalling_50hz_ticks() -> None:
    import time

    kin = KeypointKinematics()
    state0 = _body_state(ts=1.0, generation=1, openings=(1.0, 1.0))
    proprio0 = observe_proprioception(kin, state0)
    a0 = SkillAction(
        wrists=proprio0.wrists + np.array([[0.02, 0.0, 0.0], [0.0, 0.0, 0.0]]),
        wrist_quat=proprio0.wrist_quat,
        openings=(0.5, 1.0),
    )
    a1 = SkillAction(
        wrists=proprio0.wrists + np.array([[0.04, 0.0, 0.0], [0.0, 0.0, 0.0]]),
        wrist_quat=proprio0.wrist_quat,
        openings=(0.2, 1.0),
        done=True,
    )

    class _SlowInferPolicy:
        def __init__(self) -> None:
            self.calls = 0

        def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
            self.calls = 0

        def will_infer(self) -> bool:
            return True

        def act(
            self,
            proprio: SkillProprioception,
            *,
            sensors: SkillSensorPacket | None = None,
            privileged: object = None,
        ) -> SkillAction:
            self.calls += 1
            if self.calls >= 2:
                time.sleep(0.03)
            return a0 if self.calls == 1 else a1

    module = G1SkillModule(rpc_transport=_MemoryRPC, prefetch_ticks=4)
    published: list[BodyTarget] = []
    module.set_transport("body_target", LocalTransport())
    module.body_target.subscribe(published.append)
    policy = _SlowInferPolicy()
    try:
        module.set_policy_factory(lambda _v: policy)
        module.set_offers(
            (
                ActionOffer(
                    verb="place",
                    target="slot_3",
                    label="Place",
                    object_name="Slot 3",
                    requires=("idle",),
                    produces="done",
                ),
            )
        )

        async def _drive() -> list[float]:
            await module.handle_body_state(state0)
            rev = module.action_context().revision
            module.start_action(Action(verb="place", target="slot_3"), rev)
            tick_durations_ms: list[float] = []
            for i in range(10):
                t0 = time.perf_counter()
                await module.handle_body_state(_body_state(ts=1.02 + 0.02 * i, generation=1))
                tick_durations_ms.append((time.perf_counter() - t0) * 1000.0)
                await asyncio.sleep(0.02)
            return tick_durations_ms

        durations = asyncio.run(_drive())
        assert policy.calls == 2
        assert len(published) == 10
        assert not published[-1].running
        # Ticks 1..9 must NEVER block on the 30 ms second inference because prefetch ran in parallel!
        assert max(durations[1:]) < 15.0
    finally:
        module.stop()


def test_skill_module_loads_generic_manifest_on_build(tmp_path: Path) -> None:
    manifest = {
        "frame_id": "world",
        "candidate_name": "test-manifest",
        "offers": [
            {
                "verb": "pick",
                "target": "bottle_Amber02",
                "label": "Pick Amber02",
                "object_name": "Amber02",
                "position": [-0.55, 0.30, 0.80],
                "requires": ["idle"],
                "produces": "holding_Amber02",
            }
        ],
        "goal_overrides": {
            "pick:bottle_Amber02": {"hand": 0, "metadata": {"slot_idx": 3}, "max_seconds": 12.0}
        },
    }
    manifest_path = tmp_path / "skills.json"
    manifest_path.write_text(json.dumps(manifest))
    module = G1SkillModule(skills_manifest=manifest_path, rpc_transport=_MemoryRPC)
    try:
        module.build()
        ctx = module.action_context()
        assert ctx.frame_id == "world"
        assert ctx.candidate_name == "test-manifest"
        assert len(ctx.offers) == 1
        assert ctx.offers[0].target == "bottle_Amber02"
        assert ctx.offers[0].reason == "Waiting for G1 body state"
    finally:
        module.stop()


@pytest.mark.parametrize("simulation", [True, False])
def test_sonic_blueprint_skills_mode_wires_clean_seam_without_packing_legacy(
    simulation: bool,
) -> None:
    choices = {"backend": "mujoco", "scene": "packing"} if simulation else {"backend": "real"}
    bp = unitree_g1_sonic_wbc.solidify(choices={**choices, "manipulation": "skills"})
    prefix = "main/" if simulation else ""
    atoms = {a.name.removeprefix(prefix): a for a in bp.active_blueprints}

    # Clean skill seam present; legacy packing modules completely absent.
    assert "g1skillmodule" in atoms
    assert atoms["g1skillmodule"].module is G1SkillModule
    assert atoms["g1skillmodule"].module.dedicated_worker
    assert {"g1packingskills", "pickupworker", "g1packingsensors"}.isdisjoint(atoms)

    # Same 50 Hz SONIC + Dex1 coordinator and task as real hardware.
    control = atoms["ControlCoordinator"]
    assert control.module is G1Dex1MotorCoordinator
    (task,) = control.kwargs["tasks"]
    assert task.type == "g1_sonic_wbc_dex1"
    assert task.params["simulation"] is simulation
    assert task.params["walk_arm_guard"] is (not simulation)
    assert control.kwargs["feedback_clock"] == ("g1" if simulation else None)
    assert control.kwargs["tick_rate"] == task.params["tick_rate"] == 50

    # ContextualSkills resolves _provider directly to G1SkillModule.
    refs = resolve_module_refs(bp)
    assert refs[atoms["contextualskills"].name, "_provider"] == atoms["g1skillmodule"].name
    assert (refs.get((atoms["g1skillmodule"].name, "_simulation")) == "simmodule") is simulation

    # Head RGB-D + wrist cameras + coordinated Dex1 hands wired in both modes.
    if simulation:
        assert control.kwargs["reading_timeout_s"] == pytest.approx(1.0)
        assert atoms["surveyedroom"].kwargs["object_pose_rate_hz"] == 25
        assert atoms["simmodule"].kwargs["observation_hz"] == 100
        assert control.kwargs["feedback_decimation"] == 2
        assert bp.transport_map[prefix + "imu", Imu].cbor_encode()["queue_capacity"] == 16
        assert "camera/simcameramodule" in atoms
        assert atoms["camera/simcameramodule"].kwargs["sensor"].hz == 10
        assert atoms["camera/simcameramodule"].kwargs["sensor"].stamp_tolerance is None
        assert "lidar/livoxsim" not in atoms
        # Also verify recording=off solidifies cleanly without lidar stream.
        unitree_g1_sonic_wbc.solidify(
            choices={**choices, "manipulation": "skills", "recording": "off"}
        )
        assert "left_wrist_camera/simcamera" in atoms
        assert "right_wrist_camera/simcamera" in atoms
    else:
        assert control.kwargs["reading_timeout_s"] == pytest.approx(0.1)
        head = atoms["realsensecamera"]
        assert head.kwargs["align_depth_to_color"] and head.kwargs["require_metric_rgbd"]
        assert {"left_wrist", "right_wrist"} <= set(atoms)
        frames = [
            replace(a, kwargs={**config_defaults(a.module), **a.kwargs})
            for a in bp.active_blueprints
            if issubclass(a.module, TfModule)
        ]
        HardwareModule.blueprint_checks(frames)
        TfModule.blueprint_checks(frames)


def test_executor_drive_hysteresis_suppresses_sonic_replan_chatter() -> None:
    """Small policy wobbles near SONIC's walk/turn thresholds must never oscillate drive."""
    kin = KeypointKinematics()
    state = _body_state(openings=(1.0, 1.0))
    proprio = observe_proprioception(kin, state)
    executor = SkillChunkExecutor(stride=5)
    executor.start("exec-hyst", state, proprio)

    # Sequence: sub-threshold noise (0.04, 0.03) -> stays 0; real walk (-0.18, 0.0) -> walks;
    # slight dip above release (0.050) -> stays moving; drop below release (0.03) -> stops cleanly.
    actions = [
        SkillAction(wrists=proprio.wrists, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0), drive=np.array([0.04, 0.0, 0.03])),
        SkillAction(wrists=proprio.wrists, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0), drive=np.array([-0.18, 0.0, 0.0])),
        SkillAction(wrists=proprio.wrists, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0), drive=np.array([-0.050, 0.0, 0.0])),
        SkillAction(wrists=proprio.wrists, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0), drive=np.array([-0.030, 0.0, 0.0]), done=True),
    ]
    policy = _ScriptedPolicy(actions)
    per_step_drives: list[list[float]] = []
    for tick in range(20):
        t = executor.step(_body_state(ts=1.0 + 0.02 * tick), proprio, policy)
        assert t is not None
        if tick % 5 == 0:
            per_step_drives.append(t.drive.tolist())
        # Piecewise-constant within each 10 Hz segment (no intermediate 50 Hz crossings).
        assert np.allclose(t.drive, per_step_drives[-1])

    assert per_step_drives[0] == [0.0, 0.0, 0.0]
    assert per_step_drives[1] == pytest.approx([-0.18, 0.0, 0.0])
    assert per_step_drives[2] == pytest.approx([-0.050, 0.0, 0.0])
    assert per_step_drives[3] == [0.0, 0.0, 0.0]


def test_skill_module_converts_realsense_depth16_mm_to_meters() -> None:
    """RealSense 16UC1 (DEPTH16, mm) must scale to metric float32 meters; DEPTH stays meters."""
    module = G1SkillModule(rpc_transport=_MemoryRPC)
    try:
        depth_mm = np.array([[0, 500], [909, 2500]], dtype=np.uint16)
        asyncio.run(
            module.handle_depth_image(
                Image(
                    data=depth_mm,
                    format=ImageFormat.DEPTH16,
                    frame_id="camera_color_optical_frame",
                    ts=2.0,
                )
            )
        )
        pkt_real = module._sensor_packet()
        assert pkt_real.head_depth is not None
        assert pkt_real.head_depth.dtype == np.float32
        np.testing.assert_allclose(
            pkt_real.head_depth,
            np.array([[0.0, 0.5], [0.909, 2.5]], dtype=np.float32),
            atol=1e-6,
        )

        depth_m = np.array([[0.0, 0.75], [1.25, 2.0]], dtype=np.float32)
        asyncio.run(
            module.handle_depth_image(
                Image(data=depth_m, format=ImageFormat.DEPTH, frame_id="camera_optical", ts=3.0)
            )
        )
        pkt_sim = module._sensor_packet()
        assert pkt_sim.head_depth is not None
        assert pkt_sim.head_depth.dtype == np.float32
        np.testing.assert_allclose(pkt_sim.head_depth, depth_m, atol=1e-6)

        with pytest.raises(ValueError, match="metric depth"):
            asyncio.run(
                module.handle_depth_image(
                    Image(data=np.zeros((2, 2, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=4.0)
                )
            )
    finally:
        module.stop()
