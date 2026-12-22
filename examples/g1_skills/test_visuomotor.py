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

"""Unit tests for the G1 visuomotor codec, HDF5 chunk dataset, ACT policy, and DAgger."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import torch

from dimos.robot.unitree.g1.skill_control import (
    SkillAction,
    SkillGoal,
    SkillProprioception,
    SkillSensorPacket,
    wrist_to_grip,
)
from examples.g1_skills.act_policy import ACTConfig, MultiCameraACT, VisuomotorSkillPolicy
from examples.g1_skills.dagger import InterventionDAggerPolicy
from examples.g1_skills.demo_dataset import (
    SkillChunkDataset,
    compute_normalizer,
    discover_episodes,
    save_episode_h5,
)
from examples.g1_skills.harness import DecisionRecord, _resolve_portable_asset
from examples.g1_skills.train_act import _resolve_device, train_act
from examples.g1_skills.visuomotor_codec import (
    ACTION_DIM,
    CONTINUOUS_ACTION_DIM,
    GOAL_DIM,
    PROPRIO_DIM,
    NormalizerStats,
    action_to_vec,
    depth_mm_to_channels,
    encode_goal,
    encode_proprio,
    quat_wxyz_to_rot6d,
    resize_depth_mm,
    rot6d_to_quat_wxyz,
    vec_to_action,
)


def _dummy_proprio(seed: int = 0) -> SkillProprioception:
    rng = np.random.default_rng(seed)
    wrists = np.array([[0.32, 0.22, 0.14], [0.33, -0.21, 0.15]], dtype=np.float64)
    quats = Rotation.random(2, random_state=seed + 1).as_quat(scalar_first=True)
    grips = wrist_to_grip(wrists, quats)
    return SkillProprioception(
        ts=1.25 + 0.1 * seed,
        encoder_q=rng.normal(0.0, 0.2, size=(29,)),
        wrists=wrists,
        wrist_quat=quats,
        grips=grips,
        openings=(0.8, 0.2),
        finger_shaft_rad=(0.5, float("nan")),
        finger_effort=(1.2, 0.0),
        torso_pitch=0.12,
        pelvis_quat_wxyz=Rotation.from_euler("xyz", [0.02, -0.03, 0.5]).as_quat(scalar_first=True),
        pelvis_pos=np.array([0.0, 0.0, 0.77], dtype=np.float64),
    )


def _dummy_sensors(seed: int = 0) -> SkillSensorPacket:
    rng = np.random.default_rng(seed + 100)
    head_rgb = rng.integers(0, 255, size=(120, 160, 3), dtype=np.uint8)
    head_depth = rng.uniform(0.3, 1.8, size=(120, 160)).astype(np.float32)
    head_depth[0:10, 0:10] = 0.0
    left_rgb = rng.integers(0, 255, size=(120, 160, 3), dtype=np.uint8)
    right_rgb = rng.integers(0, 255, size=(120, 160, 3), dtype=np.uint8)
    return SkillSensorPacket(
        head_rgb=head_rgb,
        head_depth=head_depth,
        head_ts=1.2,
        left_wrist_rgb=left_rgb,
        left_wrist_ts=1.2,
        right_wrist_rgb=right_rgb,
        right_wrist_ts=1.2,
    )


def test_rot6d_and_action_roundtrip() -> None:
    rng = np.random.default_rng(7)
    quats = Rotation.random(16, random_state=7).as_quat(scalar_first=True)
    r6 = quat_wxyz_to_rot6d(quats)
    assert r6.shape == (16, 6)
    recovered = rot6d_to_quat_wxyz(r6)
    # Quaternions represent the same rotation iff |dot(q1, q2)| == 1.
    dots = np.abs(np.sum(quats * recovered, axis=-1))
    assert np.allclose(dots, 1.0, atol=1e-6)

    # Full SkillAction roundtrip including grips, wrist_quat, openings, pitch, yaw, drive, done.
    grips = rng.uniform(-0.3, 0.5, size=(2, 3))
    wq = Rotation.random(2, random_state=9).as_quat(scalar_first=True)
    orig = SkillAction.from_grips(
        grips=grips,
        wrist_quat=wq,
        openings=(0.15, 0.92),
        pitch=0.22,
        yaw=-0.18,
        drive=np.array([0.25, -0.05, 0.12]),
        done=True,
    )
    vec = action_to_vec(orig)
    assert vec.shape == (ACTION_DIM,)
    decoded = vec_to_action(vec, emit_yaw=True)
    assert np.allclose(decoded.wrists, orig.wrists, atol=1e-5)
    assert np.allclose(
        np.abs(np.sum(decoded.wrist_quat * orig.wrist_quat, axis=-1)), 1.0, atol=1e-5
    )
    assert np.allclose(decoded.openings, orig.openings, atol=1e-5)
    assert decoded.pitch == pytest.approx(orig.pitch, abs=1e-5)
    assert decoded.yaw == pytest.approx(orig.yaw, abs=1e-5)
    assert np.allclose(decoded.drive, orig.drive, atol=1e-5)
    assert decoded.done is True


def test_proprio_goal_and_depth_encoding() -> None:
    p = _dummy_proprio(3)
    p_vec = encode_proprio(p)
    assert p_vec.shape == (PROPRIO_DIM,)
    assert np.isfinite(p_vec).all()
    # Gravity vector in pelvis frame must be unit-norm.
    assert float(np.linalg.norm(p_vec[-3:])) == pytest.approx(1.0, abs=1e-5)

    g_pick = SkillGoal(verb="pick", target_id="Desk10/Amber02", hand=0)
    g_place = SkillGoal(verb="place", target_id="Desk10/Wine01", hand=1, metadata={"slot_idx": 4})
    g_carry = SkillGoal(verb="carry", target_id="Desk10/Tote", hand=None)
    for g in (g_pick, g_place, g_carry):
        gv = encode_goal(g)
        assert gv.shape == (GOAL_DIM,)
        assert np.isfinite(gv).all()
    assert encode_goal(g_pick)[0] == 1.0 and encode_goal(g_pick)[3] == 1.0 and encode_goal(g_pick)[5] == 1.0
    assert encode_goal(g_place)[1] == 1.0 and encode_goal(g_place)[4] == 1.0 and encode_goal(g_place)[8 + 4] == 1.0
    assert encode_goal(g_carry)[2] == 1.0 and encode_goal(g_carry)[3] == 1.0 and encode_goal(g_carry)[4] == 1.0

    # Nearest-neighbor depth resize keeps zero invalid pixels strictly zero (no edge bleed).
    depth = np.zeros((240, 320), dtype=np.float32)
    depth[60:180, 80:240] = 0.85
    mm = resize_depth_mm(depth, (160, 120))
    assert mm.shape == (120, 160)
    assert set(np.unique(mm).tolist()) <= {0, 850}
    ch = depth_mm_to_channels(mm)
    assert ch.shape == (2, 120, 160)
    assert float(ch[1, 0, 0]) == 0.0
    assert float(ch[1, 60, 80]) == 1.0


def test_h5_dataset_train_act_and_camera_only_inference(tmp_path: Path) -> None:
    data_dir = tmp_path / "demos"
    goal = SkillGoal(verb="pick", target_id="Amber02", hand=0)

    for ep in range(3):
        decisions = []
        for t in range(12):
            p = _dummy_proprio(ep * 20 + t)
            s = _dummy_sensors(ep * 20 + t)
            act = SkillAction.from_grips(
                grips=p.grips + np.array([[0.01 * t, 0.0, 0.0], [0.0, 0.0, 0.0]]),
                wrist_quat=p.wrist_quat,
                openings=(max(0.0, 1.0 - 0.08 * t), 1.0),
                pitch=0.1,
                done=(t == 11),
            )
            decisions.append(
                DecisionRecord(
                    decision_idx=t,
                    tick=t * 5,
                    sim_time=0.1 * t,
                    proprio=p,
                    sensors=s,
                    action=act,
                )
            )
        save_episode_h5(
            data_dir / "episodes" / f"pick_train_{ep:03d}.h5",
            episode_id=f"pick_train_{ep:03d}",
            skill="pick",
            goal=goal,
            decisions=decisions,
            seed=100_000 + ep,
        )

    metas = discover_episodes([data_dir], skill="pick")
    assert len(metas) == 3
    norm = compute_normalizer(metas)
    ds = SkillChunkDataset(metas, norm, chunk_size=8, augment=True, preload_ram=True)
    sample = ds[10]
    assert sample["head_rgbd"].shape == (5, 120, 160)
    assert sample["left_wrist_rgb"].shape == (3, 120, 160)
    assert sample["actions_cont"].shape == (8, CONTINUOUS_ACTION_DIM)
    assert sample["actions_done"].shape == (8,)
    assert sample["is_pad"].dtype == torch.bool
    # Step 10 of a 12-step episode has 2 valid steps (10, 11) and 6 padded tail steps.
    assert int((~sample["is_pad"]).sum().item()) == 2
    assert float(sample["actions_done"][1].item()) == 1.0
    assert float(sample["actions_done"][7].item()) == 1.0

    # Train tiny ACT offline on CPU for 4 steps and verify checkpoint load + inference.
    out_dir = tmp_path / "run"
    summary = train_act(
        [data_dir],
        out_dir,
        skill="pick",
        backbone="conv_tiny",
        pretrained=False,
        chunk_size=8,
        d_model=64,
        nhead=4,
        num_encoder_layers=2,
        num_decoder_layers=2,
        dim_feedforward=128,
        batch_size=8,
        steps=4,
        eval_every=2,
        warmup_steps=1,
        num_workers=0,
        preload_ram=True,
        device_str="cpu",
        use_bf16=False,
    )
    best_ckpt = Path(summary["best_checkpoint"])
    assert best_ckpt.exists()

    # Verify both temporal ensembling and receding-horizon inference with privileged=None.
    for te_k, horiz in ((0.01, 1), (0.0, 4)):
        pol = VisuomotorSkillPolicy.from_checkpoint(
            best_ckpt, device="cpu", temporal_ensemble_k=te_k, exec_horizon=horiz
        )
        p0 = _dummy_proprio(0)
        pol.reset(goal, p0)
        for step_i in range(6):
            act = pol.act(_dummy_proprio(step_i), sensors=_dummy_sensors(step_i), privileged=None)
            assert isinstance(act, SkillAction)
            assert np.isfinite(act.wrists).all()
            assert np.isfinite(act.wrist_quat).all()
            assert act.yaw is None  # pick skill keeps yaw=None


def test_resnet18_forward_and_mps_guard() -> None:
    cfg = ACTConfig(
        skill="place",
        backbone="resnet18",
        pretrained=False,
        chunk_size=6,
        d_model=64,
        nhead=4,
        num_encoder_layers=1,
        num_decoder_layers=1,
        num_cvae_layers=1,
        dim_feedforward=128,
    )
    model = MultiCameraACT(cfg)
    batch = {
        "head_rgbd": torch.rand(2, 5, 120, 160),
        "left_wrist_rgb": torch.rand(2, 3, 120, 160),
        "right_wrist_rgb": torch.rand(2, 3, 120, 160),
        "proprio": torch.randn(2, PROPRIO_DIM),
        "goal": torch.zeros(2, GOAL_DIM),
        "actions_cont": torch.randn(2, 6, CONTINUOUS_ACTION_DIM),
        "actions_done": torch.zeros(2, 6),
        "is_pad": torch.zeros(2, 6, dtype=torch.bool),
    }
    losses = model.compute_loss(batch)
    assert torch.isfinite(losses["loss"])
    # Small-initialized CVAE latent head prevents step-0 KL gradient explosion.
    assert float(losses["kl_loss"].item()) < 0.5
    losses["loss"].backward()

    with pytest.raises(ValueError, match="MPS"):
        _resolve_device("mps")


def test_intervention_dagger_takeover_and_labeling() -> None:
    cfg = ACTConfig(
        skill="pick",
        backbone="conv_tiny",
        pretrained=False,
        chunk_size=4,
        d_model=32,
        nhead=4,
        num_encoder_layers=1,
        num_decoder_layers=1,
        num_cvae_layers=1,
        dim_feedforward=64,
        emit_yaw=False,
    )
    model = MultiCameraACT(cfg)
    norm = NormalizerStats(
        proprio_mean=np.zeros(PROPRIO_DIM, dtype=np.float32),
        proprio_std=np.ones(PROPRIO_DIM, dtype=np.float32),
        action_mean=np.zeros(CONTINUOUS_ACTION_DIM, dtype=np.float32),
        action_std=np.ones(CONTINUOUS_ACTION_DIM, dtype=np.float32),
    )
    student = VisuomotorSkillPolicy(model, norm, device="cpu", temporal_ensemble_k=0.01)

    class _FarTeacher:
        def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
            self.seen_priv = 0

        def act(
            self,
            proprio: SkillProprioception,
            *,
            sensors: SkillSensorPacket | None = None,
            privileged: object = None,
        ) -> SkillAction:
            if privileged is not None:
                self.seen_priv += 1
            return SkillAction.from_grips(
                grips=np.array([[0.45, 0.25, 0.20], [0.45, -0.25, 0.20]], dtype=np.float64),
                wrist_quat=proprio.wrist_quat,
                openings=(0.0, 1.0),
                pitch=0.1,
                done=False,
            )

    teacher = _FarTeacher()
    dagger = InterventionDAggerPolicy(student, teacher, intervene_pos_m=0.02, intervene_streak=1)
    goal = SkillGoal(verb="pick", target_id="Amber02", hand=0)
    p0 = _dummy_proprio(0)
    dagger.reset(goal, p0)

    out = dagger.act(p0, sensors=_dummy_sensors(0), privileged={"truth": True})
    assert dagger.taken_over is True
    assert dagger.intervene_step == 0
    assert teacher.seen_priv == 1
    assert len(dagger.labeled_records) == 1
    assert np.allclose(out.wrists, dagger.labeled_records[0].action.wrists)


def test_portable_asset_resolution_for_remote_gpu_hosts(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    reset_json = tmp_path / "reset.json"
    reset_json.write_text("{}")
    sibling_usd = tmp_path / "Office.usdz"
    sibling_usd.write_bytes(b"usd")
    monkeypatch.delenv("G1_SCENE_USD", raising=False)
    resolved = _resolve_portable_asset("/nonexistent/mac/path/Office.usdz", reset_json, "G1_SCENE_USD")
    assert Path(resolved) == sibling_usd

    override = tmp_path / "override.usdz"
    monkeypatch.setenv("G1_SCENE_USD", str(override))
    assert Path(_resolve_portable_asset("/nonexistent/Office.usdz", reset_json, "G1_SCENE_USD")) == override


def test_proprio_history_and_stride8_head_parity(tmp_path: Path) -> None:
    goal = SkillGoal(verb="carry", target_id="tote")
    decisions = [
        DecisionRecord(
            decision_idx=i,
            tick=i * 5,
            sim_time=i * 0.1,
            proprio=(p := _dummy_proprio(i)),
            sensors=_dummy_sensors(i),
            action=SkillAction.from_grips(
                grips=p.grips,
                wrist_quat=p.wrist_quat,
                openings=p.openings,
                pitch=p.torso_pitch,
                done=(i == 9),
            ),
        )
        for i in range(10)
    ]
    ep_path = tmp_path / "episodes" / "carry_hist.h5"
    meta = save_episode_h5(
        ep_path,
        episode_id="carry_hist",
        skill="carry",
        goal=goal,
        decisions=decisions,
        seed=99,
    )
    norm = compute_normalizer([meta])
    ds = SkillChunkDataset(
        [meta],
        norm,
        chunk_size=4,
        proprio_history_steps=4,
        proprio_history_stride=2,
        augment=False,
        preload_ram=True,
    )
    sample_t7 = ds[7]
    assert sample_t7["proprio"].shape == (4, PROPRIO_DIM)

    cfg = ACTConfig(
        skill="carry",
        backbone="resnet18",
        pretrained=False,
        chunk_size=4,
        d_model=32,
        nhead=4,
        num_encoder_layers=1,
        num_decoder_layers=1,
        num_cvae_layers=1,
        dim_feedforward=64,
        proprio_history_steps=4,
        proprio_history_stride=2,
        head_stride=8,
    )
    model = MultiCameraACT(cfg)
    policy = VisuomotorSkillPolicy(model, norm, device="cpu", temporal_ensemble_k=0.0, exec_horizon=2)
    policy.reset(goal, decisions[0].proprio)
    for i in range(8):
        act = policy.act(decisions[i].proprio, sensors=decisions[i].sensors, privileged=None)
        assert isinstance(act, SkillAction)
    # Online ring buffer window at t=7 must match SkillChunkDataset[7] exactly: [t=1, t=3, t=5, t=7].
    online_win = policy._proprio_window_norm()
    np.testing.assert_allclose(online_win, sample_t7["proprio"].numpy(), atol=1e-5)

    # Verify stride-8 ResNet-18 head feature grid is 15x20 (double 8x10) on 120x160 inputs.
    feat = model.head_backbone(torch.zeros(1, 5, 120, 160))
    assert feat.shape == (1, 512, 15, 20)


def test_pack_and_deliver_sequencer_retries_empty_air_and_reaches_carry(tmp_path: Path) -> None:
    import asyncio
    from dataclasses import replace

    from dimos.control._control_test_helpers import LocalTransport
    from dimos.evals.environments.g1_packing import PackingConfig
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
    from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
    from dimos.msgs.sensor_msgs.JointState import JointState
    from dimos.robot.unitree.g1.body_reference import BodyState
    from dimos.robot.unitree.g1.skill_module import G1SkillModule
    from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
    from dimos.spec.actions import Action
    from examples.g1_skills.benchmarks import TOTE_SLOTS_LOCAL, PackAndDeliverCase, PackStepSpec
    from examples.g1_skills.harness import EpisodeResult
    from examples.g1_skills.pack_and_deliver import (
        ACTSkillBundle,
        PackAndDeliverSequencer,
        ReadyStancePolicy,
        build_pack_and_deliver_offers,
        detect_bottle_in_hand,
        make_act_policy_factory,
    )

    # 1. Verify onboard Dex1 finger-shaft grasp detector (zero privileged state).
    p_held = replace(
        _dummy_proprio(0),
        grips=np.array([[0.38, 0.24, 0.24], [0.18, -0.20, -0.16]], dtype=np.float64),
        finger_shaft_rad=(3.85, 5.40),
    )
    p_empty_air = replace(p_held, finger_shaft_rad=(1.15, 5.40))
    p_low = replace(
        p_held,
        grips=np.array([[0.38, 0.24, -0.05], [0.18, -0.20, -0.16]], dtype=np.float64),
    )
    assert detect_bottle_in_hand(p_held, 0) is True
    assert detect_bottle_in_hand(p_empty_air, 0) is False
    assert detect_bottle_in_hand(p_low, 0) is False

    # 2. Verify ReadyStancePolicy clears forward hands before lowering and waits for settled grips.
    ready = ReadyStancePolicy(retract_s=0.4, lower_s=0.4, max_settle_s=0.4)
    p_settled = replace(
        p_held,
        grips=np.array([[0.20, 0.23, -0.13], [0.20, -0.23, -0.13]], dtype=np.float64),
        torso_pitch=0.0,
    )
    ready.reset(SkillGoal(verb="place", target_id="ready_stance"), p_held)
    acts = [ready.act(p_held if i < 7 else p_settled) for i in range(9)]
    assert not acts[0].done
    assert not acts[7].done  # requires 2 settled ticks once ramp finishes
    assert acts[-1].done
    assert acts[-1].openings == (1.0, 1.0)
    assert abs(float(acts[-1].pitch) - 0.32) < 1e-6

    ready_zero = ReadyStancePolicy(retract_s=0.2, lower_s=0.2, max_settle_s=0.2, target_pitch=0.0)
    ready_zero.reset(SkillGoal(verb="place", target_id="ready_stance"), p_held)
    acts_zero = [ready_zero.act(p_settled) for _ in range(6)]
    assert acts_zero[-1].done and abs(float(acts_zero[-1].pitch)) < 1e-6

    # 3. Verify PackAndDeliverSequencer executes retry -> place -> ready -> carry sequence.
    plan = (
        PackStepSpec(0, "/world/Handling/Amber02", 0, 0, TOTE_SLOTS_LOCAL[0]),
        PackStepSpec(1, "/world/Handling/Amber01", 1, 2, TOTE_SLOTS_LOCAL[2]),
    )
    dummy_cfg = PackingConfig.model_construct(seed=70000)
    case = PackAndDeliverCase(
        case_id="unit_pack2",
        split="dev",
        layout="front_arc",
        config=dummy_cfg,
        plan=plan,
        carry_goal=SkillGoal(verb="carry", target_id="/world/Handling/Tote"),
    )

    class _NoopPolicy:
        def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
            _ = (goal, proprio)

        def act(self, proprio: SkillProprioception, **_: object) -> SkillAction:
            return SkillAction.from_grips(
                grips=proprio.grips, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0), done=True
            )

    seq = PackAndDeliverSequencer(
        case,
        lambda _verb: _NoopPolicy(),
        hide_privileged=True,
        render_cameras=True,
        max_pick_retries=1,
    )

    def _fake_res(spec_goal: SkillGoal, label: str) -> EpisodeResult:
        return EpisodeResult(
            goal=spec_goal,
            config=dummy_cfg,
            completed_by_policy=True,
            fault=None,
            ticks=(),
            decision_count=5,
            elapsed_sim_s=1.0,
            metadata={"label": label},
        )

    s0 = seq.next_stage(0, None, p_empty_air)
    assert s0 is not None and s0.label == "pick_0_r0" and s0.hide_privileged
    # First pick closes on empty air -> must schedule retry_ready_0 then pick_0_r1!
    s1 = seq.next_stage(1, _fake_res(s0.goal, s0.label), p_empty_air)
    assert s1 is not None and s1.label == "retry_ready_0"
    s2 = seq.next_stage(2, _fake_res(s1.goal, s1.label), p_held)
    assert s2 is not None and s2.label == "pick_0_r1"
    # Retry succeeds -> must proceed to place_0_s0 -> post_place_ready_0 -> pick_1_r0!
    s3 = seq.next_stage(3, _fake_res(s2.goal, s2.label), p_held)
    assert s3 is not None and s3.label == "place_0_s0" and s3.goal.metadata["slot_idx"] == 0
    s4 = seq.next_stage(4, _fake_res(s3.goal, s3.label), p_held)
    assert s4 is not None and s4.label == "post_place_ready_0"
    s5 = seq.next_stage(5, _fake_res(s4.goal, s4.label), p_held)
    assert s5 is not None and s5.label == "pick_1_r0" and s5.goal.hand == 1
    p_right_held = replace(
        _dummy_proprio(1),
        grips=np.array([[0.18, 0.20, -0.16], [0.38, -0.24, 0.24]], dtype=np.float64),
        finger_shaft_rad=(5.40, 3.80),
    )
    s6 = seq.next_stage(6, _fake_res(s5.goal, s5.label), p_right_held)
    assert s6 is not None and s6.label == "place_1_s2" and s6.goal.metadata["slot_idx"] == 2
    s7 = seq.next_stage(7, _fake_res(s6.goal, s6.label), p_right_held)
    assert s7 is not None and s7.label == "pre_carry_ready"
    s8 = seq.next_stage(8, _fake_res(s7.goal, s7.label), p_right_held)
    assert s8 is not None and s8.label == "carry_deliver" and s8.goal.verb == "carry"
    assert seq.next_stage(9, _fake_res(s8.goal, s8.label), p_right_held) is None

    # 4. Verify G1SkillModule executes ACT policies built via make_act_policy_factory + offers.
    norm = NormalizerStats(
        proprio_mean=np.zeros(PROPRIO_DIM, dtype=np.float32),
        proprio_std=np.ones(PROPRIO_DIM, dtype=np.float32),
        action_mean=np.zeros(CONTINUOUS_ACTION_DIM, dtype=np.float32),
        action_std=np.ones(CONTINUOUS_ACTION_DIM, dtype=np.float32),
    )
    ckpts: dict[str, Path] = {}
    for skill in ("pick", "place", "carry"):
        cfg = ACTConfig(
            skill=skill,
            backbone="conv_tiny",
            pretrained=False,
            chunk_size=4,
            d_model=32,
            nhead=4,
            num_encoder_layers=1,
            num_decoder_layers=1,
            num_cvae_layers=1,
            dim_feedforward=64,
            emit_yaw=(skill != "pick"),
        )
        m = MultiCameraACT(cfg)
        p = tmp_path / f"{skill}.pt"
        torch.save(
            {
                "config": cfg.to_dict(),
                "normalizer": norm.to_dict(),
                "model_state": m.state_dict(),
                "ema_state": m.state_dict(),
            },
            p,
        )
        ckpts[skill] = p

    factory = make_act_policy_factory(
        ACTSkillBundle(
            pick_checkpoint=ckpts["pick"],
            place_checkpoint=ckpts["place"],
            carry_checkpoint=ckpts["carry"],
            device="cpu",
        )
    )
    offers, overrides = build_pack_and_deliver_offers(case)
    module = G1SkillModule(rpc_transport=_MemoryRPC)
    published: list[Any] = []
    module.set_transport("body_target", LocalTransport())
    module.body_target.subscribe(published.append)
    try:
        module.set_policy_factory(factory)
        module.set_offers(offers, goal_overrides=overrides)
        zeros = np.zeros(29, dtype=np.float64)
        st = BodyState(
            ts=1.0,
            odom=None,
            encoder_q=zeros,
            default_q=zeros,
            planner_yaw_offset=0.0,
            openings=(1.0, 1.0),
            blocking_reason=None,
            generation=1,
            cancelled_reason=None,
            previous_q=None,
        )
        rgb = Image(data=np.zeros((16, 20, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=0.95)
        depth = Image(data=np.ones((16, 20), dtype=np.float32), format=ImageFormat.DEPTH, ts=0.95)
        info = CameraInfo(K=[500.0, 0.0, 10.0, 0.0, 500.0, 8.0, 0.0, 0.0, 1.0])
        hand_msg = JointState(name=["finger"], position=[5.4], effort=[0.0], ts=0.98)
        asyncio.run(module.handle_color_image(rgb))
        asyncio.run(module.handle_depth_image(depth))
        asyncio.run(module.handle_camera_info(info))
        asyncio.run(module.handle_left_wrist_image(rgb))
        asyncio.run(module.handle_right_wrist_image(rgb))
        asyncio.run(module.handle_left_motor_state(hand_msg))
        asyncio.run(module.handle_right_motor_state(hand_msg))
        asyncio.run(module.handle_body_state(st))

        for act_req in (
            Action(verb="pick", target="bottle_Amber02"),
            Action(verb="place", target="tote_slot_0_Amber02"),
            Action(verb="carry", target="blue_tote"),
        ):
            res = module.start_action(act_req, module.action_context().revision)
            assert res.state == "running"
            asyncio.run(module.handle_body_state(replace(st, ts=st.ts + 0.02)))
            assert len(published) > 0
            module.cancel_action(res.id)
    finally:
        module.stop()


def test_place_split_covers_all_hand_occupancy_slot_combinations() -> None:
    """Ensure occ=5, slot=3 (Office.usdz layout) is never aliased out of Place splits."""
    from examples.g1_skills.benchmarks import generate_place_split
    from examples.g1_skills.harness import load_reference_config

    reset_json = Path(
        "/Users/pimvandenbosch/.codex/visualizations/2026/12/17/"
        "01a283aa-16a1-7741-904e-c717ed110c09/office20/capture/reset.json"
    )
    if not reset_json.exists():
        pytest.skip("Office reset.json fixture not present on this host")
    base_cfg = load_reference_config(reset_json)
    cases = generate_place_split(base_cfg, "train", count=64, randomize_physics=False, randomize_delays=False)
    combos = {(c.hand, c.occupancy, c.target_slot_idx) for c in cases}
    # Left-hand crowded slot 3 (Office.usdz front-left empty slot with 5 bottles packed) MUST exist!
    assert (0, 5, 3) in combos
    assert (0, 5, 0) in combos
    assert (0, 5, 1) in combos
    assert (0, 5, 4) in combos
    assert (1, 5, 2) in combos
    assert (1, 5, 5) in combos


def test_wide_splits_cover_all_bottle_families_and_clutter() -> None:
    """Verify wide=True covers Amber, Chestnut, Wine, foreground distractors, and wider poses."""
    from examples.g1_skills.benchmarks import (
        generate_carry_split,
        generate_pick_split,
        generate_place_split,
    )
    from examples.g1_skills.harness import load_reference_config

    reset_json = Path(
        "/Users/pimvandenbosch/.codex/visualizations/2026/12/17/"
        "01a283aa-16a1-7741-904e-c717ed110c09/office20/capture/reset.json"
    )
    if not reset_json.exists():
        pytest.skip("Office reset.json fixture not present on this host")
    base_cfg = load_reference_config(reset_json)

    pick_wide = generate_pick_split(base_cfg, "train", count=48, wide=True, randomize_camera_noise=True)
    pick_fams = {c.goal.target_id.rsplit("/", 1)[-1].rstrip("0123456789") for c in pick_wide}
    assert pick_fams == {"Amber", "Chestnut", "Wine"}

    place_wide = generate_place_split(base_cfg, "train", count=64, wide=True, randomize_camera_noise=True)
    place_fams = {c.place_goal.target_id.rsplit("/", 1)[-1].rstrip("0123456789") for c in place_wide}
    assert place_fams == {"Amber", "Chestnut", "Wine"}
    assert (0, 5, 3) in {(c.hand, c.occupancy, c.target_slot_idx) for c in place_wide}
    # Foreground loose distractors present on Desk 10 (x > -0.75) in wide mode.
    assert any(
        any(xy[0] > -0.75 for xy in c.config.additional_loose_xy_m.values())
        for c in place_wide
        if c.occupancy < 5
    )

    carry_wide = generate_carry_split(base_cfg, "train", count=24, wide=True, randomize_camera_noise=True)
    assert len(carry_wide) == 24
    assert max(c.config.pose_delay_ticks for c in carry_wide) >= 3


def test_phase_boost_upsamples_carry_contact_steps(tmp_path: Path) -> None:
    """Verify phase_boost upweights non-walking contact/grasp steps in Carry datasets."""
    data_dir = tmp_path / "carry_demos"
    goal = SkillGoal(verb="carry", target_id="Tote", hand=None)
    decisions = []
    for t in range(10):
        p = _dummy_proprio(t)
        s = _dummy_sensors(t)
        # First 4 steps stationary (Desk-10 rim grasp), last 6 walking.
        drive = np.array([0.0, 0.0, 0.0]) if t < 4 else np.array([0.20, 0.0, 0.0])
        act = SkillAction.from_grips(
            grips=p.grips,
            wrist_quat=p.wrist_quat,
            openings=(0.5, 0.5),
            pitch=0.1,
            yaw=0.0,
            drive=drive,
            done=(t == 9),
        )
        decisions.append(
            DecisionRecord(decision_idx=t, tick=t * 5, sim_time=0.1 * t, proprio=p, sensors=s, action=act)
        )
    save_episode_h5(
        data_dir / "episodes" / "carry_000.h5",
        episode_id="carry_000",
        skill="carry",
        goal=goal,
        decisions=decisions,
        seed=1,
    )
    metas = discover_episodes([data_dir], skill="carry")
    norm = compute_normalizer(metas)
    ds = SkillChunkDataset(metas, norm, chunk_size=4, augment=False, preload_ram=True, phase_boost=3.0)
    assert ds.sample_weights[:4] == [3.0, 3.0, 3.0, 3.0]
    assert ds.sample_weights[4:] == [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]


def test_spawned_act_policy_worker_matches_in_process(tmp_path: Path) -> None:
    """Fresh-exec inference worker reproduces in-process ACT outputs and will_infer() flags."""
    from examples.g1_skills.pack_and_deliver import policy_factory_from_manifest

    norm = NormalizerStats(
        proprio_mean=np.zeros(PROPRIO_DIM, dtype=np.float32),
        proprio_std=np.ones(PROPRIO_DIM, dtype=np.float32),
        action_mean=np.zeros(CONTINUOUS_ACTION_DIM, dtype=np.float32),
        action_std=np.ones(CONTINUOUS_ACTION_DIM, dtype=np.float32),
    )
    ckpts: dict[str, str] = {}
    for skill in ("pick", "place", "carry"):
        cfg = ACTConfig(
            skill=skill,
            backbone="conv_tiny",
            pretrained=False,
            chunk_size=4,
            d_model=32,
            nhead=4,
            num_encoder_layers=1,
            num_decoder_layers=1,
            num_cvae_layers=1,
            dim_feedforward=64,
            proprio_history_steps=2,
            emit_yaw=(skill != "pick"),
        )
        m = MultiCameraACT(cfg)
        p = tmp_path / f"{skill}.pt"
        torch.save(
            {
                "config": cfg.to_dict(),
                "normalizer": norm.to_dict(),
                "model_state": m.state_dict(),
                "ema_state": m.state_dict(),
            },
            p,
        )
        ckpts[skill] = str(p)

    device = "mps" if torch.backends.mps.is_available() else "cpu"
    manifest = {
        "device": device,
        "spawn_inference_worker": True,
        "num_threads": 1,
        "warmup": True,
        "pick_exec_horizon": 2,
        "place_exec_horizon": 2,
        "carry_exec_horizon": 3,
        "temporal_ensemble_k": 0.0,
        "checkpoints": ckpts,
    }
    spawned_factory = policy_factory_from_manifest(manifest)
    cpu_factory = policy_factory_from_manifest(
        {**manifest, "device": "cpu", "spawn_inference_worker": False}
    )
    try:
        for verb in ("pick", "place", "carry"):
            goal = SkillGoal(verb=verb, target_id="t", hand=0 if verb != "carry" else None)
            p_spawn = spawned_factory(verb)
            p_cpu = cpu_factory(verb)
            p_spawn.reset(goal, _dummy_proprio(0))
            p_cpu.reset(goal, _dummy_proprio(0))
            for step in range(5):
                assert p_spawn.will_infer() == p_cpu.will_infer()
                prop = _dummy_proprio(step)
                sens = _dummy_sensors(step)
                a_spawn = p_spawn.act(prop, sensors=sens)
                a_cpu = p_cpu.act(prop, sensors=sens)
                np.testing.assert_allclose(a_spawn.wrists, a_cpu.wrists, atol=1e-4)
                np.testing.assert_allclose(a_spawn.openings, a_cpu.openings, atol=1e-4)
                assert a_spawn.done == a_cpu.done
    finally:
        spawned_factory._mps_client.close()  # type: ignore[attr-defined]


def test_split_episodes_stable_across_dataset_growth_and_full_val_coverage(tmp_path: Path) -> None:
    """Hash split never leaks train->val on dataset growth, and val evaluates all data dirs."""
    from examples.g1_skills.demo_dataset import EpisodeMeta
    from examples.g1_skills.train_act import _split_episodes

    base_eps = [
        EpisodeMeta(
            path=tmp_path / "base" / "episodes" / f"base_{i:03d}.h5",
            episode_id=f"base_{i:03d}",
            skill="carry",
            source="teacher",
            num_steps=10,
            seed=i,
        )
        for i in range(60)
    ]
    base_train, base_val = _split_episodes(base_eps, val_fraction=0.15, seed=42)
    base_train_ids = {ep.episode_id for ep in base_train}
    base_val_ids = {ep.episode_id for ep in base_val}
    assert base_train_ids and base_val_ids

    extra_eps = [
        EpisodeMeta(
            path=tmp_path / "dagger" / "episodes" / f"dagger_{i:03d}.h5",
            episode_id=f"dagger_{i:03d}",
            skill="carry",
            source="dagger_r01",
            num_steps=10,
            seed=1000 + i,
            weight=3.0,
        )
        for i in range(40)
    ]
    grown_train, grown_val = _split_episodes(base_eps + extra_eps, val_fraction=0.15, seed=42)
    grown_train_ids = {ep.episode_id for ep in grown_train}
    grown_val_ids = {ep.episode_id for ep in grown_val}

    # Zero train -> val leakage for existing episodes, and both sources represented in val.
    assert base_train_ids.issubset(grown_train_ids)
    assert base_train_ids.isdisjoint(grown_val_ids)
    assert base_val_ids.issubset(grown_val_ids)
    assert any(eid.startswith("dagger_") for eid in grown_val_ids)


def test_raw_tensors_and_gpu_batch_prep_match_cpu_dataset(tmp_path: Path) -> None:
    """raw_tensors=True + prepare_batch_on_device matches CPU SkillChunkDataset exactly (no aug) and supports aug."""
    from torch.utils.data import DataLoader

    from examples.g1_skills.demo_dataset import NormalizerDeviceTensors, prepare_batch_on_device

    data_dir = tmp_path / "raw_ds"
    goal = SkillGoal(verb="place", target_id="Amber02", hand=0, metadata={"slot_idx": 2})
    decisions = []
    for t in range(8):
        p = _dummy_proprio(t)
        s = _dummy_sensors(t)
        act = SkillAction.from_grips(
            grips=p.grips, wrist_quat=p.wrist_quat, openings=(0.4, 1.0), pitch=0.1, yaw=0.05, done=(t == 7)
        )
        decisions.append(
            DecisionRecord(decision_idx=t, tick=t * 5, sim_time=0.1 * t, proprio=p, sensors=s, action=act)
        )
    mask = np.array([False, False, True, True, True, False, False, False], dtype=np.bool_)
    save_episode_h5(
        data_dir / "episodes" / "place_000.h5",
        episode_id="place_000",
        skill="place",
        goal=goal,
        decisions=decisions,
        seed=7,
        source="dagger_r01",
        intervention_mask=mask,
    )
    metas = discover_episodes([data_dir], skill="place", dagger_weight=3.0)
    norm = compute_normalizer(metas)

    ds_cpu = SkillChunkDataset(metas, norm, chunk_size=4, proprio_history_steps=2, augment=False, raw_tensors=False)
    ds_raw = SkillChunkDataset(metas, norm, chunk_size=4, proprio_history_steps=2, augment=False, raw_tensors=True)
    # Selective intervention_mask weighting: only steps 2..4 get 3.0x weight.
    assert ds_raw.sample_weights == [1.0, 1.0, 3.0, 3.0, 3.0, 1.0, 1.0, 1.0]

    cpu_batch = next(iter(DataLoader(ds_cpu, batch_size=4, shuffle=False)))
    raw_batch = next(iter(DataLoader(ds_raw, batch_size=4, shuffle=False)))
    norm_dev = NormalizerDeviceTensors.from_stats(norm, torch.device("cpu"))
    prepped = prepare_batch_on_device(raw_batch, norm_dev, torch.device("cpu"), augment=False)
    for key in ("head_rgbd", "left_wrist_rgb", "right_wrist_rgb", "proprio", "goal", "actions_cont", "actions_done"):
        torch.testing.assert_close(prepped[key], cpu_batch[key], atol=1e-5, rtol=1e-5)

    aug_prepped = prepare_batch_on_device(
        raw_batch, norm_dev, torch.device("cpu"), augment=True, proprio_noise_std=0.004
    )
    assert aug_prepped["head_rgbd"].shape == cpu_batch["head_rgbd"].shape
    assert float(aug_prepped["head_rgbd"][:, :3].min()) >= 0.0
    assert float(aug_prepped["head_rgbd"][:, :3].max()) <= 1.0


def test_failure_guided_sampler_prioritizes_failures_without_replacement() -> None:
    """FailureGuidedSampler upweights [False] > unvisited > [True] and never duplicates within a round."""
    from examples.g1_skills.dagger import FailureGuidedSampler

    sampler = FailureGuidedSampler(size=20)
    sampler.observe(0, False)
    sampler.observe(1, True)
    probs = sampler.probabilities()
    # Failed seed strictly higher than unvisited, unvisited strictly higher than passed.
    assert probs[0] > probs[2] > probs[1]
    assert probs[0] > 2.0 * probs[2]
    assert probs[0] > 10.0 * probs[1]

    rng = np.random.default_rng(123)
    draw = sampler.sample(rng, 15).tolist()
    assert len(draw) == 15
    assert len(set(draw)) == 15


def test_intervention_dagger_debounces_and_hands_back_control() -> None:
    """InterventionDAggerPolicy ignores 1-tick blips, intervenes on sustained drift, and hands back."""
    from examples.g1_skills.dagger import InterventionDAggerPolicy

    class _ScriptedPolicy:
        def __init__(self, xs: list[float]) -> None:
            self._xs = xs
            self._i = 0
            self._action_buffer = [1, 2, 3]

        def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
            _ = (goal, proprio)
            self._i = 0

        def _record_proprio(self, proprio: SkillProprioception) -> None:
            _ = proprio

        def act(
            self, proprio: SkillProprioception, *, sensors: SkillSensorPacket | None = None, privileged: Any = None
        ) -> SkillAction:
            _ = (sensors, privileged)
            x = self._xs[min(self._i, len(self._xs) - 1)]
            self._i += 1
            grips = proprio.grips.copy()
            grips[0, 0] = x
            return SkillAction.from_grips(grips=grips, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0))

    # Teacher always wants x=0.30.
    # Student: 1-tick blip (0.45 at t=1) -> benign (0.31) -> sustained drift (0.45 at t=4,5,6) -> recovers (0.31).
    student_xs = [0.30, 0.45, 0.31, 0.31, 0.45, 0.45, 0.45, 0.31, 0.31, 0.31, 0.31, 0.31]
    teacher_xs = [0.30] * 20
    student = _ScriptedPolicy(student_xs)
    teacher = _ScriptedPolicy(teacher_xs)
    dag = InterventionDAggerPolicy(
        student,  # type: ignore[arg-type]
        teacher,
        intervene_pos_m=0.08,
        intervene_streak=3,
        min_takeover_steps=2,
        handback_ratio=0.5,
        always_takeover_after_intervene=False,
    )
    goal = SkillGoal(verb="pick", target_id="Amber02", hand=0)
    p0 = _dummy_proprio(0)
    dag.reset(goal, p0)

    for _step in range(11):
        dag.act(p0, sensors=SkillSensorPacket(), privileged=None)

    # 1-tick blip at t=1 must NOT trigger takeover; 3-tick streak at t=4,5,6 triggers at t=6.
    assert dag.intervene_step == 6
    assert dag.intervention_count == 1
    # Teacher runs at t=6,7, then hands control back to student at t=8 (since 0.31 is within 0.04 of 0.30)!
    assert dag.taken_over is False
    assert dag.student_steps > dag.teacher_steps
    mask = dag.build_intervention_mask(lead_in_steps=2)
    assert mask.shape == (11,)
    assert bool(mask[4]) and bool(mask[6]) and not bool(mask[10])


def test_policy_needs_render_respects_will_infer() -> None:
    """Harness render gating skips camera rendering when will_infer() is False and not recording."""
    from examples.g1_skills.harness import _policy_needs_render

    class _ChunkPolicy:
        def __init__(self, flag: bool) -> None:
            self.flag = flag

        def reset(self, goal: SkillGoal, proprio: SkillProprioception) -> None:
            _ = (goal, proprio)

        def act(
            self, proprio: SkillProprioception, *, sensors: SkillSensorPacket | None = None, privileged: Any = None
        ) -> SkillAction:
            _ = (sensors, privileged)
            return SkillAction.from_grips(grips=proprio.grips, wrist_quat=proprio.wrist_quat, openings=(1.0, 1.0))

        def will_infer(self) -> bool:
            return self.flag

    assert _policy_needs_render(_ChunkPolicy(False), record_decisions=False, deferred_render=False) is False
    assert _policy_needs_render(_ChunkPolicy(True), record_decisions=False, deferred_render=False) is True
    assert _policy_needs_render(_ChunkPolicy(False), record_decisions=True, deferred_render=False) is True
    assert _policy_needs_render(_ChunkPolicy(True), record_decisions=True, deferred_render=True) is False


def test_walk_with_tote_and_composed_deliver_policy_zero_privileged() -> None:
    """WalkWithTotePolicy is strictly onboard (will_infer=False) and ComposedDeliverTotePolicy sequences cleanly."""
    from dataclasses import replace

    from examples.g1_skills.harness import sample_live_drift
    from examples.g1_skills.tote_skills import (
        ComposedDeliverTotePolicy,
        WalkWithToteConfig,
        WalkWithTotePolicy,
        detect_tote_clamped_onboard,
    )

    walk = WalkWithTotePolicy(WalkWithToteConfig())
    assert walk.will_infer() is False

    # Arbitrary rotated desk layout: start facing +Y, destination 2.5 m away facing -Y.
    p0 = _dummy_proprio(0)
    q_start = Rotation.from_euler("z", 0.5 * np.pi).as_quat(scalar_first=True)
    p_start = SkillProprioception(
        ts=0.0,
        encoder_q=p0.encoder_q,
        wrists=p0.wrists,
        wrist_quat=p0.wrist_quat,
        grips=np.array([[0.365, 0.140, 0.220], [0.325, -0.140, 0.220]], dtype=np.float64),
        openings=(0.0, 0.0),
        finger_shaft_rad=(1.25, 1.18),
        finger_effort=(-0.28, -0.27),
        torso_pitch=0.06,
        pelvis_quat_wxyz=q_start,
        pelvis_pos=np.array([0.0, 0.0, 0.775], dtype=np.float64),
    )
    # Onboard bilateral Dex1 clamp detector distinguishes clamped rim from empty jaws or unlifted grips.
    assert detect_tote_clamped_onboard(p_start) is True
    assert detect_tote_clamped_onboard(replace(p_start, finger_shaft_rad=(0.62, 1.25))) is False
    assert detect_tote_clamped_onboard(replace(p_start, finger_effort=(-0.02, -0.28))) is False
    assert (
        detect_tote_clamped_onboard(
            replace(p_start, grips=np.array([[0.34, 0.14, 0.05], [0.34, -0.14, 0.05]]))
        )
        is False
    )

    goal = SkillGoal(
        verb="carry",
        target_id="/world/Handling/Tote",
        hand=None,
        metadata={"goal_xy_m": (1.5, -2.0), "dest_yaw_rad": -0.5 * np.pi, "dest_standoff_m": 0.425},
    )
    walk.reset(goal, p_start)
    # Preserves nonzero tote yaw at handoff instead of wrenching wide-yaw totes square.
    assert abs(walk._handoff_yaw) > 0.10
    act0 = walk.act(p_start, sensors=None, privileged=None)
    assert isinstance(act0, SkillAction)
    # Initial handoff_hold_s keeps feet planted before backing up, then backs up along -start_fwd.
    assert float(np.linalg.norm(act0.drive)) < 1e-9
    act_walk = act0
    for _ in range(7):
        act_walk = walk.act(p_start, sensors=None, privileged=None)
    assert float(act_walk.drive[0]) < -0.10
    assert act_walk.openings == (0.0, 0.0)
    assert act_walk.done is False

    # Verify ComposedDeliverTotePolicy transitions grasp -> walk (will_infer=False) -> set_down -> done.
    class _OneStepPolicy:
        def __init__(self, infer_flag: bool) -> None:
            self._infer = infer_flag
            self.calls = 0

        def will_infer(self) -> bool:
            return self._infer

        def reset(self, _g: SkillGoal, _p: SkillProprioception) -> None:
            pass

        def act(
            self, proprio: SkillProprioception, *, sensors: SkillSensorPacket | None = None, privileged: Any = None
        ) -> SkillAction:
            _ = (sensors, privileged)
            self.calls += 1
            return SkillAction.from_grips(
                grips=proprio.grips, wrist_quat=proprio.wrist_quat, openings=(0.0, 0.0), done=True
            )

    g_pol = _OneStepPolicy(True)
    w_pol = _OneStepPolicy(False)
    s_pol = _OneStepPolicy(True)
    comp = ComposedDeliverTotePolicy(g_pol, w_pol, s_pol)
    comp.reset(goal, p_start)
    assert comp.active_stage == "grasp_tote" and comp.will_infer() is True
    a1 = comp.act(p_start)
    assert a1.done is False and comp.active_stage == "walk_with_tote" and comp.will_infer() is False
    a2 = comp.act(p_start)
    assert a2.done is False and comp.active_stage == "set_down_tote" and comp.will_infer() is True
    a3 = comp.act(p_start)
    assert a3.done is True
    assert g_pol.calls == 1 and w_pol.calls == 1 and s_pol.calls == 1

    # Verify automatic retry via retry_ready when first grasp misses rim, and safe stop on exhausted retries.
    p_empty = replace(p_start, finger_shaft_rad=(0.60, 0.60), finger_effort=(0.0, 0.0))
    comp_retry = ComposedDeliverTotePolicy(
        _OneStepPolicy(True), _OneStepPolicy(False), _OneStepPolicy(True), max_grasp_retries=1
    )
    comp_retry.reset(goal, p_empty)
    a_miss = comp_retry.act(p_empty)
    assert a_miss.done is False and comp_retry.active_stage == "retry_ready"
    assert comp_retry.grasp_retry_count == 1
    p_settled_ready = replace(
        p_empty,
        grips=np.array([[0.20, 0.23, -0.13], [0.20, -0.23, -0.13]], dtype=np.float64),
        torso_pitch=0.16,
    )
    for _ in range(30):
        comp_retry.act(p_settled_ready)
        if comp_retry.active_stage == "grasp_tote":
            break
    assert comp_retry.active_stage == "grasp_tote"
    # Second attempt still unclamped -> aborts safely at Desk 10 (never enters walk_with_tote).
    a_abort = comp_retry.act(p_empty)
    assert a_abort.done is True and comp_retry.active_stage == "done"

    # Verify sample_live_drift is deterministic and within expected Desk-10 drift envelope.
    d1 = sample_live_drift(12345)
    d2 = sample_live_drift(12345)
    assert d1 == d2
    assert -0.045 <= d1.robot_dx_m <= 0.035 and -0.11 <= d1.robot_dyaw_rad <= 0.11
    assert -0.045 <= d1.tote_dx_m <= 0.025 and -0.10 <= d1.tote_dyaw_rad <= 0.10


def test_flow_matching_dinov2_and_spatial_goal_heatmap_end_to_end(tmp_path: Path) -> None:
    """Flow-Matching head + 2D spatial goal heatmap trains, saves, loads, and infers cleanly; DINOv2-S/14 forward matches."""
    from examples.g1_skills.demo_dataset import (
        NormalizerDeviceTensors,
        prepare_batch_on_device,
        save_episode_arrays_h5,
    )
    from examples.g1_skills.visuomotor_codec import (
        project_world_point_to_head_uv,
        render_spatial_goal_heatmap_np,
        resolve_deployable_goal_uv,
    )

    # 1. Verify onboard FK projection lands inside [0, 1]^2 for Desk 10 tote center.
    p = _dummy_proprio(0)
    p_desk10 = SkillProprioception(
        ts=0.0,
        encoder_q=np.zeros(29, dtype=np.float64),
        wrists=p.wrists,
        wrist_quat=p.wrist_quat,
        grips=p.grips,
        openings=(1.0, 1.0),
        finger_shaft_rad=(5.4, 5.4),
        finger_effort=(0.0, 0.0),
        torso_pitch=0.0,
        pelvis_quat_wxyz=Rotation.from_euler("z", np.pi).as_quat(scalar_first=True),
        pelvis_pos=np.array([-0.152, 0.520, 0.793], dtype=np.float64),
    )
    uv = project_world_point_to_head_uv((-0.595, 0.520, 0.815), p_desk10)
    assert uv is not None and 0.40 <= uv[0] <= 0.65 and 0.40 <= uv[1] <= 0.65
    gmap = render_spatial_goal_heatmap_np(uv, (160, 120))
    assert gmap.shape == (1, 120, 160) and float(gmap.max()) > 0.95

    # Deployable resolver uses goal_xy_m onboard for set_down_tote (zero privileged state).
    p_desk11 = SkillProprioception(
        ts=0.0,
        encoder_q=np.zeros(29, dtype=np.float64),
        wrists=p.wrists,
        wrist_quat=p.wrist_quat,
        grips=p.grips,
        openings=(0.0, 0.0),
        finger_shaft_rad=(2.0, 2.0),
        finger_effort=(0.5, 0.5),
        torso_pitch=0.06,
        pelvis_quat_wxyz=Rotation.from_euler("z", 0.0).as_quat(scalar_first=True),
        pelvis_pos=np.array([0.828, 0.520, 0.793], dtype=np.float64),
    )
    sd_goal = SkillGoal(
        verb="carry",
        target_id="/world/Handling/Tote",
        metadata={"subskill": "set_down_tote", "goal_xy_m": (1.253, 0.520), "dest_height_m": 0.777},
    )
    sd_uv = resolve_deployable_goal_uv(sd_goal, p_desk11, _dummy_sensors(0))
    assert sd_uv is not None and 0.35 <= sd_uv[0] <= 0.65 and 0.35 <= sd_uv[1] <= 0.65

    # 2. Save episodes with goal_uv, train Flow-Matching + spatial goal offline on CPU, load & infer.
    data_dir = tmp_path / "fm_demos"
    for ep in range(3):
        t_len = 10
        rng = np.random.default_rng(ep + 500)
        save_episode_arrays_h5(
            data_dir / "episodes" / f"set_down_tote_{ep:03d}.h5",
            episode_id=f"set_down_tote_{ep:03d}",
            skill="set_down_tote",
            seed=200_000 + ep,
            source="teacher",
            head_rgb=rng.integers(0, 255, size=(t_len, 120, 160, 3), dtype=np.uint8),
            head_depth_mm=rng.integers(400, 1400, size=(t_len, 120, 160), dtype=np.uint16),
            left_wrist_rgb=rng.integers(0, 255, size=(t_len, 120, 160, 3), dtype=np.uint8),
            right_wrist_rgb=rng.integers(0, 255, size=(t_len, 120, 160, 3), dtype=np.uint8),
            proprio=rng.normal(0.0, 0.1, size=(t_len, PROPRIO_DIM)).astype(np.float32),
            goal=encode_goal(sd_goal),
            actions=rng.normal(0.0, 0.1, size=(t_len, ACTION_DIM)).astype(np.float32),
            sim_time=np.arange(t_len, dtype=np.float32) * 0.1,
            goal_uv=np.tile(np.array([[0.52, 0.51]], dtype=np.float32), (t_len, 1)),
        )

    out_dir = tmp_path / "fm_run"
    summary = train_act(
        [data_dir],
        out_dir,
        skill="set_down_tote",
        backbone="conv_tiny",
        policy_head="flow_matching",
        use_spatial_goal=True,
        flow_steps=4,
        pretrained=False,
        chunk_size=8,
        d_model=64,
        nhead=4,
        num_encoder_layers=2,
        num_decoder_layers=2,
        dim_feedforward=128,
        batch_size=8,
        steps=4,
        eval_every=2,
        warmup_steps=1,
        num_workers=0,
        preload_ram=True,
        device_str="cpu",
        use_bf16=False,
    )
    assert summary["policy_head"] == "flow_matching"
    assert summary["use_spatial_goal"] is True
    pol = VisuomotorSkillPolicy.from_checkpoint(
        Path(summary["best_checkpoint"]), device="cpu", temporal_ensemble_k=0.01, exec_horizon=1
    )
    # Flow-Matching must auto-disable temporal ensembling so independent noise samples never mode-average.
    assert pol.temporal_ensemble_k == 0.0
    assert pol.exec_horizon == 4
    pol.reset(sd_goal, p_desk11)
    act = pol.act(p_desk11, sensors=_dummy_sensors(1), privileged=None)
    assert isinstance(act, SkillAction)

    # 3. Verify GPU/raw_tensors spatial goal heatmap prep produces 6-channel head_rgbd cleanly.
    metas = discover_episodes([data_dir], skill="set_down_tote")
    norm = compute_normalizer(metas)
    raw_ds = SkillChunkDataset(
        metas, norm, chunk_size=8, raw_tensors=True, use_spatial_goal=True
    )
    sample0 = raw_ds[0]
    batch = {k: v.unsqueeze(0) for k, v in sample0.items()}
    prep = prepare_batch_on_device(
        batch,
        NormalizerDeviceTensors.from_stats(norm, torch.device("cpu")),
        torch.device("cpu"),
        augment=True,
        use_spatial_goal=True,
    )
    assert prep["head_rgbd"].shape == (1, 6, 120, 160)

    # 4. Verify DINOv2-ViT-S/14 + Flow-Matching + Spatial Goal forward pass (offline pretrained=False).
    dino_cfg = ACTConfig(
        skill="grasp_tote",
        backbone="dinov2_vits14",
        policy_head="flow_matching",
        pretrained=False,
        use_spatial_goal=True,
        flow_steps=2,
        chunk_size=8,
        d_model=192,
        nhead=6,
        num_encoder_layers=1,
        num_decoder_layers=1,
        dim_feedforward=384,
    )
    dino_model = MultiCameraACT(dino_cfg).eval()
    with torch.inference_mode():
        # Feed 120x160 (legacy) tensors and verify seamless auto-resize to 168x224 inside DINOv2 path.
        out = dino_model(
            torch.rand(1, 6, 120, 160),
            torch.rand(1, 3, 120, 160),
            torch.rand(1, 3, 120, 160),
            torch.randn(1, PROPRIO_DIM),
            torch.zeros(1, GOAL_DIM),
        )
    assert out["pred_cont"].shape == (1, 8, CONTINUOUS_ACTION_DIM)
    assert out["pred_done_logits"].shape == (1, 8)
    assert torch.isfinite(out["pred_cont"]).all()



