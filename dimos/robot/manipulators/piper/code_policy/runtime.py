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

"""Persistent Code-as-Policy Python execution environment and Unix-socket daemon."""

from __future__ import annotations

import ast
from collections.abc import Mapping
import contextlib
import io
import json
import math
import os
from pathlib import Path
import socket
import traceback
from typing import Any, Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    DATASET_HOME_JOINTS,
    PARK_JOINTS,
    PiperHCalibration,
)
from dimos.robot.manipulators.piper.code_policy.hardware import (
    GRIPPER_BALL_CLOSE_M,
    GRIPPER_CLOTH_CLOSE_M,
    GRIPPER_OPEN_M,
)
from dimos.robot.manipulators.piper.code_policy.perception import (
    PerceptionSummary,
    analyze_camera_frame,
    workspace_mask_from_3d_bounds,
)
from dimos.robot.manipulators.piper.code_policy.recorder import CaPRunRecorder

UInt8Image = NDArray[np.uint8]
FloatArray = NDArray[np.float64]


class ArmBackend(Protocol):
    """Protocol implemented by PiperPolicyArm (and lightweight test doubles)."""

    calib: PiperHCalibration

    def read_state_7d(self) -> FloatArray: ...
    def snapshot_dict(self) -> dict[str, Any]: ...
    def move_joints_smooth(
        self,
        goal_joints_6d: list[float] | tuple[float, ...] | FloatArray,
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        fps: float = 30.0,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_joints",
    ) -> FloatArray: ...
    def move_flange_pose6(
        self,
        pose6: list[float],
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_flange",
    ) -> FloatArray: ...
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
    ) -> FloatArray: ...
    def set_gripper(
        self,
        width_m: float,
        effort: int | None = None,
        hold_s: float = 0.55,
        phase: str = "gripper",
    ) -> FloatArray: ...
    def park_safely(self) -> FloatArray: ...


class CameraBackend(Protocol):
    """Protocol implemented by ThreeCameraRig (and lightweight test doubles)."""

    def capture_all(self, fresh_after_mono: float | None = None) -> dict[str, UInt8Image]: ...
    def latest_all(self) -> dict[str, UInt8Image]: ...


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, str | int | float | bool):
        return value
    if isinstance(value, np.ndarray):
        return _json_safe(value.tolist())
    if isinstance(value, np.generic):
        return _json_safe(value.item())
    if isinstance(value, Mapping):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [_json_safe(v) for v in value]
    return repr(value)


class PiperCodePolicyEnv:
    """Embodied Code-as-Policy runtime binding perception, manipulation, and recording."""

    def __init__(
        self,
        arm: ArmBackend,
        cameras: CameraBackend,
        recorder: CaPRunRecorder,
        calib: PiperHCalibration | None = None,
    ) -> None:
        self.arm = arm
        self.cameras = cameras
        self.recorder = recorder
        self.calib = calib or arm.calib

        self._last_annotated: dict[str, UInt8Image] = {}
        self._last_perception: dict[str, Any] = {}
        self.namespace: dict[str, Any] = {
            "__builtins__": __builtins__,
            "math": math,
            "np": np,
            "env": self,
            "calib": self.calib,
            "DATASET_HOME_JOINTS": DATASET_HOME_JOINTS,
            "PARK_JOINTS": PARK_JOINTS,
            "GRIPPER_OPEN_M": GRIPPER_OPEN_M,
            "GRIPPER_CLOTH_CLOSE_M": GRIPPER_CLOTH_CLOSE_M,
            "GRIPPER_BALL_CLOSE_M": GRIPPER_BALL_CLOSE_M,
            # Policy-callable embodied primitives:
            "observe_all": self.observe_all,
            "move_to_overhead_scan": self.move_to_overhead_scan,
            "triangulate_scene_3d": self.triangulate_scene_3d,
            "wrist_uv_to_3d_at_height": self.wrist_uv_to_3d_at_height,
            "move_tcp": self.move_tcp,
            "set_gripper": self.set_gripper,
            "pick_and_remove_cloth": self.pick_and_remove_cloth,
            "pick_and_place_tennis_ball": self.pick_and_place_tennis_ball,
            "park_arm": self.park_arm,
            "log_metric": self.recorder.log_metric,
        }

    # ------------------------------------------------------------------
    # Embodied Perception & Action Primitives exposed to Policy Code
    # ------------------------------------------------------------------

    def observe_all(
        self,
        note: str = "",
        x_bounds: tuple[float, float] = (0.145, 0.465),
        y_bounds: tuple[float, float] = (-0.235, 0.235),
    ) -> dict[str, Any]:
        """Capture synchronized frames from all 3 cameras and run bin/ball/cloth perception."""
        frames = self.cameras.capture_all()
        q7 = self.arm.read_state_7d()
        summaries: dict[str, PerceptionSummary] = {}
        annotated: dict[str, UInt8Image] = {}

        for cam_name, rgb in frames.items():
            is_wrist = cam_name == "wrist"
            valid_mask = None
            if is_wrist:
                h, w = rgb.shape[:2]
                valid_mask = workspace_mask_from_3d_bounds(
                    (h, w),
                    q7[:6],
                    self.calib,
                    x_bounds=x_bounds,
                    y_bounds=y_bounds,
                )
            summary, ann = analyze_camera_frame(
                rgb,
                view_name=cam_name,
                valid_mask=valid_mask,
                is_wrist_view=is_wrist,
                extra_note=note,
            )
            summaries[cam_name] = summary
            annotated[cam_name] = ann

        # If wrist sees the tennis ball or top cloth, also project approximate 3D @ h=4.5cm above table.
        wrist_3d_hints: dict[str, Any] = {}
        wrist_sum = summaries.get("wrist")
        if wrist_sum is not None and "wrist" in frames:
            wh, ww = frames["wrist"].shape[:2]
            if wrist_sum.ball_det is not None:
                p_ball = self.calib.wrist_pixel_to_plane_3d(
                    wrist_sum.ball_det.center_uv,
                    q7[:6],
                    height_above_table_m=0.036,
                    image_size=(ww, wh),
                )
                wrist_3d_hints["ball_est_3d_at_36mm"] = [round(float(v), 4) for v in p_ball]
            if wrist_sum.cloth_candidates:
                top_cloth = wrist_sum.cloth_candidates[0]
                p_cloth = self.calib.wrist_pixel_to_plane_3d(
                    top_cloth.grasp_uv,
                    q7[:6],
                    height_above_table_m=0.050,
                    image_size=(ww, wh),
                )
                wrist_3d_hints["top_cloth_est_3d_at_50mm"] = [round(float(v), 4) for v in p_cloth]

        payload: dict[str, Any] = {
            "robot": self.arm.snapshot_dict(),
            "cameras": {k: v.to_dict() for k, v in summaries.items()},
            "wrist_3d_hints": wrist_3d_hints,
        }
        self._last_annotated = annotated
        self._last_perception = payload
        return payload

    def move_to_overhead_scan(
        self,
        x_focus: float = 0.275,
        y_focus: float = 0.0,
        z_flange: float = 0.318,
        pitch_deg: float = 7.0,
        gripper_m: float = GRIPPER_OPEN_M,
    ) -> dict[str, Any]:
        """Move wrist camera to a high-clearance overhead scan pose above the bin and observe."""
        self.recorder.set_phase("overhead_scan")
        pose6 = self.calib.camera_overhead_flange_pose6(
            x_target=x_focus,
            y_target=y_focus,
            z_flange=z_flange,
            pitch_deg=pitch_deg,
        )
        self.arm.move_flange_pose6(
            pose6,
            gripper_m=gripper_m,
            duration_s=2.4,
            phase="overhead_scan",
        )
        return self.observe_all(note=f"scan({x_focus:.2f},{y_focus:.2f},zf={z_flange:.2f})")

    def wrist_uv_to_3d_at_height(
        self,
        uv: tuple[float, float],
        height_above_table_m: float,
    ) -> list[float]:
        """Project current wrist pixel (u, v) to 3D base coordinates at height_above_table_m."""
        q7 = self.arm.read_state_7d()
        frames = self.cameras.latest_all()
        wh, ww = frames["wrist"].shape[:2]
        pt = self.calib.wrist_pixel_to_plane_3d(
            uv,
            q7[:6],
            height_above_table_m=height_above_table_m,
            image_size=(ww, wh),
        )
        return [float(pt[0]), float(pt[1]), float(pt[2])]

    def triangulate_scene_3d(
        self,
        pose_a_focus: tuple[float, float] = (0.255, -0.025),
        pose_b_focus: tuple[float, float] = (0.320, 0.035),
        z_flange: float = 0.318,
    ) -> dict[str, Any]:
        """Acquire two calibrated overhead wrist views (~8cm baseline) and triangulate 3D ball/cloth poses."""
        obs_a = self.move_to_overhead_scan(
            x_focus=pose_a_focus[0],
            y_focus=pose_a_focus[1],
            z_flange=z_flange,
        )
        qa = self.arm.read_state_7d()[:6].copy()
        frames_a = self.cameras.latest_all()
        wh, ww = frames_a["wrist"].shape[:2]

        obs_b = self.move_to_overhead_scan(
            x_focus=pose_b_focus[0],
            y_focus=pose_b_focus[1],
            z_flange=z_flange,
        )
        qb = self.arm.read_state_7d()[:6].copy()

        result: dict[str, Any] = {
            "view_a": obs_a["cameras"].get("wrist"),
            "view_b": obs_b["cameras"].get("wrist"),
            "tennis_ball_3d": None,
            "cloth_3d": None,
        }

        ball_a = (obs_a["cameras"].get("wrist") or {}).get("tennis_ball")
        ball_b = (obs_b["cameras"].get("wrist") or {}).get("tennis_ball")
        if ball_a is not None and ball_b is not None:
            uv_a = (float(ball_a["center_uv"][0]), float(ball_a["center_uv"][1]))
            uv_b = (float(ball_b["center_uv"][0]), float(ball_b["center_uv"][1]))
            pt_3d, gap_m = self.calib.triangulate_wrist_rays_3d(
                uv_a,
                qa,
                uv_b,
                qb,
                image_size=(ww, wh),
            )
            result["tennis_ball_3d"] = {
                "xyz_base_m": [round(float(v), 4) for v in pt_3d],
                "height_above_table_m": round(self.calib.height_above_table(pt_3d), 4),
                "ray_gap_mm": round(gap_m * 1000.0, 2),
                "adjacent_cloth_ratio": ball_b["adjacent_cloth_ratio"],
                "equiv_diameter_px": ball_b["equiv_diameter_px"],
            }
        elif ball_b is not None:
            uv_b = (float(ball_b["center_uv"][0]), float(ball_b["center_uv"][1]))
            pt_est = self.calib.wrist_pixel_to_plane_3d(uv_b, qb, 0.036, image_size=(ww, wh))
            result["tennis_ball_3d"] = {
                "xyz_base_m": [round(float(v), 4) for v in pt_est],
                "height_above_table_m": 0.036,
                "ray_gap_mm": None,
                "adjacent_cloth_ratio": ball_b["adjacent_cloth_ratio"],
                "equiv_diameter_px": ball_b["equiv_diameter_px"],
            }

        cloths_b = (obs_b["cameras"].get("wrist") or {}).get("cloth_candidates") or []
        cloths_a = (obs_a["cameras"].get("wrist") or {}).get("cloth_candidates") or []
        if cloths_b:
            cb = cloths_b[0]
            uv_cb = (float(cb["grasp_uv"][0]), float(cb["grasp_uv"][1]))
            # Estimate cloth surface height (use triangulated centroid if consistent across views, else 0.052m).
            cloth_xyz = self.calib.wrist_pixel_to_plane_3d(uv_cb, qb, 0.052, image_size=(ww, wh))
            ray_gap_mm: float | None = None
            if cloths_a:
                ca = cloths_a[0]
                pt_c, gap_c = self.calib.triangulate_wrist_rays_3d(
                    (float(ca["centroid_uv"][0]), float(ca["centroid_uv"][1])),
                    qa,
                    (float(cb["centroid_uv"][0]), float(cb["centroid_uv"][1])),
                    qb,
                    image_size=(ww, wh),
                )
                h_c = self.calib.height_above_table(pt_c)
                if gap_c < 0.025 and 0.015 <= h_c <= 0.125:
                    cloth_xyz = self.calib.wrist_pixel_to_plane_3d(
                        uv_cb,
                        qb,
                        h_c,
                        image_size=(ww, wh),
                    )
                    ray_gap_mm = round(gap_c * 1000.0, 2)
            result["cloth_3d"] = {
                "grasp_xyz_base_m": [round(float(v), 4) for v in cloth_xyz],
                "height_above_table_m": round(self.calib.height_above_table(cloth_xyz), 4),
                "grasp_yaw_rad": math.radians(float(cb["grasp_yaw_deg"])),
                "covers_ball": bool(cb["covers_ball"]),
                "ray_gap_mm": ray_gap_mm,
            }

        self._last_perception["triangulation_3d"] = result
        return result

    def move_tcp(
        self,
        x: float,
        y: float,
        z: float,
        yaw_rad: float = 0.0,
        pitch_rad: float | None = None,
        gripper_m: float | None = None,
        duration_s: float = 2.2,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_tcp",
    ) -> dict[str, Any]:
        """Move TCP smoothly to (x, y, z) in base frame with high-Z safety checks."""
        self.recorder.set_phase(phase)
        self.arm.move_tcp(
            x_tcp=x,
            y_tcp=y,
            z_tcp=z,
            yaw_rad=yaw_rad,
            pitch_rad=pitch_rad,
            gripper_m=gripper_m,
            duration_s=duration_s,
            min_tcp_clearance_m=min_tcp_clearance_m,
            phase=phase,
        )
        return self.arm.snapshot_dict()

    def set_gripper(
        self,
        width_m: float,
        effort: int | None = None,
        hold_s: float = 0.6,
        phase: str = "set_gripper",
    ) -> dict[str, Any]:
        """Set gripper opening width in metres."""
        self.recorder.set_phase(phase)
        self.arm.set_gripper(width_m=width_m, effort=effort, hold_s=hold_s, phase=phase)
        return self.arm.snapshot_dict()

    def pick_and_remove_cloth(
        self,
        grasp_x: float,
        grasp_y: float,
        grasp_z: float,
        drop_x: float,
        drop_y: float,
        yaw_rad: float = 0.0,
        safe_transit_z: float = 0.185,
    ) -> dict[str, Any]:
        """Execute high-clearance top-down pinch on occluding cloth and drop it outside the bin."""
        z_tbl_grasp = self.calib.table_z_at(grasp_x, grasp_y)
        safe_grasp_z = max(z_tbl_grasp + 0.016, min(0.115, grasp_z))
        z_tbl_drop = self.calib.table_z_at(drop_x, drop_y)
        drop_z = z_tbl_drop + 0.075

        self.set_gripper(GRIPPER_OPEN_M, hold_s=0.35, phase="cloth_open_gripper")
        self.move_tcp(
            grasp_x,
            grasp_y,
            safe_transit_z,
            yaw_rad=yaw_rad,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=2.2,
            phase="cloth_pre_grasp",
        )
        self.move_tcp(
            grasp_x,
            grasp_y,
            safe_grasp_z,
            yaw_rad=yaw_rad,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=2.0,
            phase="cloth_descend",
        )
        after_close = self.set_gripper(
            GRIPPER_CLOTH_CLOSE_M,
            effort=2600,
            hold_s=0.75,
            phase="cloth_pinch",
        )
        pinched_width = float(after_close["gripper_m"])
        self.move_tcp(
            grasp_x,
            grasp_y,
            safe_transit_z,
            yaw_rad=yaw_rad,
            gripper_m=GRIPPER_CLOTH_CLOSE_M,
            duration_s=2.0,
            phase="cloth_lift_clear_of_bin",
        )
        self.move_tcp(
            drop_x,
            drop_y,
            safe_transit_z,
            yaw_rad=0.0,
            gripper_m=GRIPPER_CLOTH_CLOSE_M,
            duration_s=2.3,
            phase="cloth_transit_outside_bin",
        )
        self.move_tcp(
            drop_x,
            drop_y,
            drop_z,
            yaw_rad=0.0,
            gripper_m=GRIPPER_CLOTH_CLOSE_M,
            duration_s=1.5,
            phase="cloth_lower_drop",
        )
        self.set_gripper(GRIPPER_OPEN_M, hold_s=0.55, phase="cloth_release")
        self.move_tcp(
            drop_x,
            drop_y,
            safe_transit_z,
            yaw_rad=0.0,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=1.5,
            phase="cloth_retract",
        )
        obs_after = self.observe_all(note="after_cloth_removal")
        return {
            "pinched_gripper_m": round(pinched_width, 5),
            "grasped_material": pinched_width > 0.0045,
            "grasp_xyz": [round(grasp_x, 4), round(grasp_y, 4), round(safe_grasp_z, 4)],
            "drop_xy": [round(drop_x, 4), round(drop_y, 4)],
            "post_observation": obs_after,
        }

    def pick_and_place_tennis_ball(
        self,
        ball_x: float,
        ball_y: float,
        ball_z: float,
        place_x: float,
        place_y: float,
        yaw_rad: float = 0.0,
        safe_transit_z: float = 0.172,
        squeeze_width_m: float = GRIPPER_BALL_CLOSE_M,
    ) -> dict[str, Any]:
        """Grasp exposed ~65mm tennis ball at pure-vertical equator orientation, verify grip width, and place onto table."""
        z_tbl_ball = self.calib.table_z_at(ball_x, ball_y)
        grasp_z = max(z_tbl_ball + 0.020, min(0.085, ball_z))
        hover_z = z_tbl_ball + 0.095
        z_tbl_place = self.calib.table_z_at(place_x, place_y)
        place_z = z_tbl_place + 0.034

        self.set_gripper(0.070, effort=2400, hold_s=0.45, phase="ball_max_open_gripper")
        # Keep yaw=0 at high transit above bin rim so J5 remains well inside its 87-deg joint limit.
        self.move_tcp(
            ball_x,
            ball_y,
            safe_transit_z,
            yaw_rad=0.0,
            gripper_m=0.070,
            duration_s=2.2,
            phase="ball_high_transit",
        )
        self.move_tcp(
            ball_x,
            ball_y,
            hover_z,
            yaw_rad=yaw_rad,
            pitch_rad=0.0,
            gripper_m=0.070,
            duration_s=1.5,
            phase="ball_pre_grasp_vertical",
        )
        self.move_tcp(
            ball_x,
            ball_y,
            grasp_z,
            yaw_rad=yaw_rad,
            pitch_rad=0.0,
            gripper_m=0.070,
            duration_s=1.8,
            phase="ball_descend_vertical",
        )
        closed_snap = self.set_gripper(
            squeeze_width_m,
            effort=3000,
            hold_s=0.90,
            phase="ball_grasp_squeeze",
        )
        grasped_gap_m = float(closed_snap["gripper_m"])
        self.move_tcp(
            ball_x,
            ball_y,
            hover_z,
            yaw_rad=yaw_rad,
            pitch_rad=0.0,
            gripper_m=squeeze_width_m,
            duration_s=1.3,
            phase="ball_lift_mid",
        )
        self.move_tcp(
            ball_x,
            ball_y,
            safe_transit_z,
            yaw_rad=0.0,
            gripper_m=squeeze_width_m,
            duration_s=1.8,
            phase="ball_lift_out_of_bin",
        )
        lifted_snap = self.arm.snapshot_dict()
        lifted_gap_m = float(lifted_snap["gripper_m"])
        holding_ball = lifted_gap_m >= 0.045

        if holding_ball:
            self.move_tcp(
                place_x,
                place_y,
                safe_transit_z,
                yaw_rad=0.0,
                gripper_m=squeeze_width_m,
                duration_s=2.4,
                phase="ball_transit_to_table",
            )
            self.move_tcp(
                place_x,
                place_y,
                place_z,
                yaw_rad=0.0,
                pitch_rad=0.0,
                gripper_m=squeeze_width_m,
                duration_s=1.9,
                phase="ball_lower_to_table",
            )
            self.set_gripper(0.070, hold_s=0.65, phase="ball_release_on_table")
            self.move_tcp(
                place_x,
                place_y,
                safe_transit_z,
                yaw_rad=0.0,
                gripper_m=0.070,
                duration_s=1.7,
                phase="ball_retract_after_place",
            )
        else:
            self.set_gripper(0.070, hold_s=0.4, phase="ball_missed_reopen")

        obs_after = self.observe_all(note="after_ball_pick_attempt")
        return {
            "holding_ball": holding_ball,
            "grasped_gap_m": round(grasped_gap_m, 5),
            "lifted_gap_m": round(lifted_gap_m, 5),
            "grasp_xyz": [round(ball_x, 4), round(ball_y, 4), round(grasp_z, 4)],
            "place_xyz": [round(place_x, 4), round(place_y, 4), round(place_z, 4)],
            "post_observation": obs_after,
        }

    def park_arm(self) -> dict[str, Any]:
        """Safely lift and fold the Piper arm back to PARK_JOINTS."""
        self.recorder.set_phase("park")
        self.arm.park_safely()
        return self.arm.snapshot_dict()

    # ------------------------------------------------------------------
    # Code-as-Policy Execution Engine (REPL with full intermediate logging)
    # ------------------------------------------------------------------

    def execute_policy(self, step_name: str, code: str) -> dict[str, Any]:
        """Execute one Python policy block in the persistent namespace and record all intermediate data."""
        import time as _time

        t0 = _time.monotonic()
        self.recorder.set_phase(f"policy:{step_name}")
        state_before = self.arm.snapshot_dict()
        frames_before = self.cameras.latest_all()
        self._last_annotated = {}
        self._last_perception = {}

        stdout_buf = io.StringIO()
        return_val: Any = None
        status = "ok"
        error_text: str | None = None

        try:
            parsed = ast.parse(code, filename=f"<policy:{step_name}>", mode="exec")
            last_expr: ast.Expression | None = None
            if parsed.body and isinstance(parsed.body[-1], ast.Expr):
                expr_node = parsed.body.pop()
                last_expr = ast.Expression(expr_node.value)
                ast.fix_missing_locations(parsed)
                ast.fix_missing_locations(last_expr)

            with contextlib.redirect_stdout(stdout_buf):
                if parsed.body:
                    exec(compile(parsed, f"<policy:{step_name}>", "exec"), self.namespace)
                if last_expr is not None:
                    return_val = eval(
                        compile(last_expr, f"<policy:{step_name}>", "eval"),
                        self.namespace,
                    )
        except Exception:
            status = "error"
            error_text = traceback.format_exc()

        duration_s = _time.monotonic() - t0
        state_after = self.arm.snapshot_dict()
        frames_after = self.cameras.capture_all()
        if not self._last_annotated:
            q7 = self.arm.read_state_7d()
            summaries: dict[str, Any] = {}
            annotated: dict[str, UInt8Image] = {}
            for cname, rgb in frames_after.items():
                is_wrist = cname == "wrist"
                vmask = (
                    workspace_mask_from_3d_bounds(rgb.shape[:2], q7[:6], self.calib)
                    if is_wrist
                    else None
                )
                s, ann = analyze_camera_frame(
                    rgb,
                    view_name=cname,
                    valid_mask=vmask,
                    is_wrist_view=is_wrist,
                    extra_note=step_name,
                )
                summaries[cname] = s.to_dict()
                annotated[cname] = ann
            self._last_annotated = annotated
            self._last_perception = {"cameras": summaries, "robot": state_after}

        safe_ret = _json_safe(return_val)
        step_dir = self.recorder.record_policy_step(
            step_name=step_name,
            policy_code=code,
            status=status,
            stdout_text=stdout_buf.getvalue(),
            return_value=safe_ret,
            duration_s=duration_s,
            state_before=state_before,
            state_after=state_after,
            frames_before=frames_before,
            frames_after=frames_after,
            annotated_frames=self._last_annotated,
            perception_data=_json_safe(self._last_perception),
            error_text=error_text,
        )
        return {
            "status": status,
            "step_name": step_name,
            "duration_s": round(duration_s, 3),
            "stdout": stdout_buf.getvalue(),
            "return_value": safe_ret,
            "error": error_text,
            "step_dir": str(step_dir),
            "state_after": state_after,
        }


def serve_policy_daemon(env: PiperCodePolicyEnv, socket_path: str) -> None:
    """Serve persistent Code-as-Policy execution requests over a local Unix domain socket."""
    sock_file = Path(socket_path)
    if sock_file.exists():
        sock_file.unlink()
    sock_file.parent.mkdir(parents=True, exist_ok=True)

    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(str(sock_file))
    os.chmod(sock_file, 0o600)
    server.listen(4)
    server.settimeout(0.5)

    shutdown_requested = False
    try:
        while not shutdown_requested:
            try:
                conn, _ = server.accept()
            except TimeoutError:
                continue
            with conn:
                chunks: list[bytes] = []
                while True:
                    data = conn.recv(65536)
                    if not data:
                        break
                    chunks.append(data)
                    if b"\n" in data:
                        break
                raw = b"".join(chunks).decode("utf-8").strip()
                if not raw:
                    continue
                req = json.loads(raw)
                cmd = req.get("cmd", "exec")
                if cmd == "ping":
                    resp: dict[str, Any] = {
                        "ok": True,
                        "run_dir": str(env.recorder.run_dir),
                        "state": env.arm.snapshot_dict(),
                    }
                elif cmd == "exec":
                    res = env.execute_policy(
                        step_name=str(req.get("step_name", "policy_step")),
                        code=str(req["code"]),
                    )
                    resp = {"ok": res["status"] == "ok", "result": res}
                elif cmd == "shutdown":
                    shutdown_requested = True
                    resp = {"ok": True, "run_dir": str(env.recorder.run_dir)}
                else:
                    resp = {"ok": False, "error": f"Unknown command: {cmd}"}
                conn.sendall((json.dumps(resp, ensure_ascii=False) + "\n").encode("utf-8"))
    finally:
        server.close()
        if sock_file.exists():
            sock_file.unlink()


def send_daemon_request(
    socket_path: str,
    payload: dict[str, Any],
    timeout_s: float = 120.0,
) -> dict[str, Any]:
    """Send a JSON request to the running Piper Code-as-Policy Unix-socket daemon."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(timeout_s)
        client.connect(socket_path)
        client.sendall((json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8"))
        chunks: list[bytes] = []
        while True:
            chunk = client.recv(65536)
            if not chunk:
                break
            chunks.append(chunk)
            if b"\n" in chunk:
                break
    return dict(json.loads(b"".join(chunks).decode("utf-8")))
