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

"""Hermetic unit tests for Piper 3-camera Code-as-Policy kinematics, perception, and recorder."""

from __future__ import annotations

from collections.abc import Generator
import json
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
import pytest

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    DATASET_HOME_JOINTS,
    PiperHCalibration,
    T_to_pose6,
    fk_T,
    inv_T,
    pose6_to_T,
    solve_ik_bounded,
)
from dimos.robot.manipulators.piper.code_policy.perception import (
    detect_bin_2d,
    detect_occluding_cloth_2d,
    detect_tennis_ball_2d,
)
from dimos.robot.manipulators.piper.code_policy.recorder import CaPRunRecorder
from dimos.robot.manipulators.piper.code_policy.runtime import PiperCodePolicyEnv

UInt8Image = NDArray[np.uint8]
FloatArray = NDArray[np.float64]


def _project_base_point_to_wrist_uv(
    point_base: FloatArray,
    joints_6d: FloatArray,
    calib: PiperHCalibration,
) -> tuple[float, float]:
    t_bw = fk_T(joints_6d) @ calib.T_flange_wrist
    t_wb = inv_T(t_bw)
    p_cam = t_wb[:3, :3] @ point_base + t_wb[:3, 3]
    rvec = np.zeros((3, 1), dtype=np.float64)
    tvec = np.zeros((3, 1), dtype=np.float64)
    proj, _ = cv2.projectPoints(
        p_cam.reshape(1, 1, 3),
        rvec,
        tvec,
        calib.K_wrist,
        calib.dist_wrist,
    )
    uv = proj.reshape(2)
    return float(uv[0]), float(uv[1])


def _make_synthetic_bin_scene() -> UInt8Image:
    # Warm bright wooden table background (RGB).
    rgb = np.full((720, 1280, 3), (195, 160, 122), dtype=np.uint8)
    # Grey plastic bin outer rim & lighter grey interior floor.
    cv2.rectangle(rgb, (310, 130), (960, 580), (105, 108, 112), thickness=cv2.FILLED)
    cv2.rectangle(rgb, (355, 175), (915, 535), (76, 78, 82), thickness=cv2.FILLED)
    # Optic yellow-green tennis ball partially covered by a dark black cloth.
    cv2.circle(rgb, (720, 390), 42, (186, 214, 52), thickness=cv2.FILLED)
    cloth_poly = np.array(
        [[520, 260], [712, 315], [705, 430], [500, 445]],
        dtype=np.int32,
    )
    cv2.fillConvexPoly(rgb, cloth_poly, (22, 24, 26))
    return rgb


@pytest.fixture
def recorder(tmp_path: Path) -> Generator[CaPRunRecorder, None, None]:
    rec = CaPRunRecorder(run_dir=tmp_path / "cap_run", video_fps=5)
    try:
        yield rec
    finally:
        rec.close()


class _FakeArm:
    def __init__(self, calib: PiperHCalibration) -> None:
        self.calib = calib
        self._state = np.array([*DATASET_HOME_JOINTS, 0.068], dtype=np.float64)

    def read_state_7d(self) -> FloatArray:
        return self._state.copy()

    def snapshot_dict(self) -> dict[str, Any]:
        pose6 = T_to_pose6(fk_T(self._state[:6]))
        tcp = self.calib.tcp_position_from_joints(self._state[:6])
        return {
            "joints_7d": [round(float(v), 5) for v in self._state],
            "flange_pose6": [round(float(v), 5) for v in pose6],
            "tcp_xyz": [round(float(v), 5) for v in tcp],
            "tcp_height_above_table_m": round(self.calib.height_above_table(tcp), 5),
            "gripper_m": round(float(self._state[6]), 5),
        }

    def move_joints_smooth(
        self,
        goal_joints_6d: list[float] | tuple[float, ...] | FloatArray,
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        fps: float = 30.0,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_joints",
    ) -> FloatArray:
        self._state[:6] = np.asarray(goal_joints_6d[:6], dtype=np.float64)
        if gripper_m is not None:
            self._state[6] = float(gripper_m)
        return self._state.copy()

    def move_flange_pose6(
        self,
        pose6: list[float],
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_flange",
    ) -> FloatArray:
        q_sol = solve_ik_bounded(pose6_to_T(pose6), self._state[:6])
        assert q_sol is not None
        return self.move_joints_smooth(q_sol, gripper_m=gripper_m, phase=phase)

    def move_tcp(
        self,
        x_tcp: float,
        y_tcp: float,
        z_tcp: float,
        yaw_rad: float = 0.0,
        pitch_rad: float | None = None,
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_tcp",
    ) -> FloatArray:
        pose6 = self.calib.tcp_to_flange_pose6(
            x_tcp, y_tcp, z_tcp, yaw_rad=yaw_rad, pitch_rad=pitch_rad
        )
        return self.move_flange_pose6(pose6, gripper_m=gripper_m, phase=phase)

    def set_gripper(
        self,
        width_m: float,
        effort: int | None = None,
        hold_s: float = 0.55,
        phase: str = "gripper",
    ) -> FloatArray:
        self._state[6] = float(width_m)
        return self._state.copy()

    def park_safely(self) -> FloatArray:
        self._state = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.068], dtype=np.float64)
        return self._state.copy()


class _FakeCameras:
    def __init__(self, scene: UInt8Image) -> None:
        self._scene = scene

    def capture_all(self, fresh_after_mono: float | None = None) -> dict[str, UInt8Image]:
        return {
            "wrist": self._scene.copy(),
            "fixed_d455": self._scene.copy(),
            "fixed_d435i": self._scene.copy(),
        }

    def latest_all(self) -> dict[str, UInt8Image]:
        return self.capture_all()


def test_ik_and_two_view_wrist_triangulation_recover_3d_target() -> None:
    calib = PiperHCalibration.load()
    pose_a = calib.camera_overhead_flange_pose6(0.24, -0.03, z_flange=0.315)
    pose_b = calib.camera_overhead_flange_pose6(0.32, 0.04, z_flange=0.315)
    qa = solve_ik_bounded(pose6_to_T(pose_a), DATASET_HOME_JOINTS)
    qb = solve_ik_bounded(pose6_to_T(pose_b), DATASET_HOME_JOINTS)
    assert qa is not None
    assert qb is not None

    true_ball_base = np.array([0.285, 0.015, 0.042], dtype=np.float64)
    uv_a = _project_base_point_to_wrist_uv(true_ball_base, qa, calib)
    uv_b = _project_base_point_to_wrist_uv(true_ball_base, qb, calib)

    est_3d, gap_m = calib.triangulate_wrist_rays_3d(uv_a, qa, uv_b, qb)
    assert gap_m < 1e-4
    assert np.allclose(est_3d, true_ball_base, atol=1e-3)


def test_perception_detects_bin_occluding_cloth_and_tennis_ball() -> None:
    scene = _make_synthetic_bin_scene()

    bin_det = detect_bin_2d(scene, is_wrist_view=True)
    assert bin_det is not None

    ball_det = detect_tennis_ball_2d(scene, search_mask=bin_det.interior_mask, is_wrist_view=True)
    assert ball_det is not None
    assert math.hypot(ball_det.center_uv[0] - 720.0, ball_det.center_uv[1] - 390.0) < 18.0
    assert ball_det.adjacent_cloth_ratio > 0.10

    cloths = detect_occluding_cloth_2d(
        scene,
        search_mask=bin_det.interior_mask,
        ball_det=ball_det,
        is_wrist_view=True,
    )
    assert len(cloths) == 1
    assert cloths[0].covers_ball is True
    # Pinch point stays strictly on the cloth body, clear of the ball center.
    assert (
        math.hypot(
            cloths[0].grasp_uv[0] - ball_det.center_uv[0],
            cloths[0].grasp_uv[1] - ball_det.center_uv[1],
        )
        > 35.0
    )


def test_code_policy_env_persists_intermediate_step_artifacts_and_namespace(
    recorder: CaPRunRecorder,
) -> None:
    calib = PiperHCalibration.load()
    arm = _FakeArm(calib)
    cameras = _FakeCameras(_make_synthetic_bin_scene())
    env = PiperCodePolicyEnv(arm=arm, cameras=cameras, recorder=recorder, calib=calib)

    recorder.record_telemetry_tick(
        joints_7d=arm.read_state_7d(),
        cmd_7d=arm.read_state_7d(),
        flange_pose6=T_to_pose6(fk_T(arm.read_state_7d()[:6])),
        tcp_xyz=calib.tcp_position_from_joints(arm.read_state_7d()[:6]),
        phase="unit_test",
    )

    res1 = env.execute_policy(
        "scan_bin",
        "obs = observe_all('initial')\nball_uv = obs['cameras']['wrist']['tennis_ball']['center_uv']\nprint('ball_uv=', ball_uv)\nball_uv",
    )
    assert res1["status"] == "ok"
    assert "ball_uv=" in res1["stdout"]
    assert len(res1["return_value"]) == 2

    # Namespace persists across Code-as-Policy steps.
    res2 = env.execute_policy("reuse_var", "round(ball_uv[0], 1)")
    assert res2["status"] == "ok"
    assert res2["return_value"] == round(res1["return_value"][0], 1)

    step1_dir = Path(res1["step_dir"])
    assert (step1_dir / "policy_code.py").is_file()
    assert (step1_dir / "step_record.json").is_file()
    assert (step1_dir / "wrist_annotated.jpg").is_file()
    assert (step1_dir / "fixed_d455_annotated.jpg").is_file()
    assert (step1_dir / "fixed_d435i_annotated.jpg").is_file()
    assert (step1_dir / "multiview_annotated.jpg").is_file()

    summary = json.loads((recorder.run_dir / "run_summary.json").read_text(encoding="utf-8"))
    assert summary["num_steps"] == 2
    assert summary["num_telemetry_samples"] == 1
    assert (recorder.telemetry_dir / "trajectory.npz").is_file()
