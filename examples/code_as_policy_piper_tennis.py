#!/usr/bin/env python3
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

"""Code-as-Policy runner for finding and retrieving a tennis ball from a bin with Piper + 3 cameras.

Modes:
  1. Persistent interactive Code-as-Policy daemon (continuous 3-camera MP4 + 30Hz state recording):
       uv run python examples/code_as_policy_piper_tennis.py daemon --can-port can1
       uv run python examples/code_as_policy_piper_tennis.py exec --step scan --code "move_to_overhead_scan()"
       uv run python examples/code_as_policy_piper_tennis.py shutdown

  2. Standalone multi-stage autonomous Code-as-Policy execution:
       uv run python examples/code_as_policy_piper_tennis.py autonomous --can-port can1
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
from typing import Any

from dimos.robot.manipulators.piper.code_policy.calibration_data import PiperHCalibration
from dimos.robot.manipulators.piper.code_policy.hardware import (
    DEFAULT_THREE_CAMERA_SPECS,
    PiperPolicyArm,
    ThreeCameraRig,
)
from dimos.robot.manipulators.piper.code_policy.recorder import CaPRunRecorder
from dimos.robot.manipulators.piper.code_policy.runtime import (
    PiperCodePolicyEnv,
    send_daemon_request,
    serve_policy_daemon,
)

DEFAULT_SOCKET_PATH = "/tmp/dimos_piper_cap.sock"


AUTONOMOUS_CAP_STEPS: tuple[tuple[str, str], ...] = (
    (
        "01_overhead_multiview_triangulation",
        """
scene_3d = triangulate_scene_3d(
    pose_a_focus=(0.385, 0.035),
    pose_b_focus=(0.430, 0.075),
    z_flange=0.318,
)
print("Initial 3D triangulation:", scene_3d)
scene_3d
""",
    ),
    (
        "02_iterative_uncover_cloth_policy",
        """
removed_cloths = 0
drop_zones = [(0.230, 0.225), (0.270, 0.225), (0.205, 0.225)]
for attempt in range(3):
    ball = scene_3d.get("tennis_ball_3d")
    cloth = scene_3d.get("cloth_3d")
    ball_occluded = (
        ball is None
        or float(ball.get("equiv_diameter_px") or 0.0) < 120.0
    )
    if not ball_occluded or cloth is None:
        print(f"Tennis ball sufficiently exposed after {removed_cloths} cloth removals:", ball)
        break
    gx, gy, gz = cloth["grasp_xyz_base_m"]
    dx, dy = drop_zones[min(attempt, len(drop_zones) - 1)]
    print(f"[Attempt {attempt + 1}] Removing occluding cloth at ({gx:.3f}, {gy:.3f}, {gz:.3f}) -> ({dx:.3f}, {dy:.3f})")
    pick_and_remove_cloth(gx, gy, gz, dx, dy, yaw_rad=cloth["grasp_yaw_rad"], safe_transit_z=0.175)
    removed_cloths += 1
    scene_3d = triangulate_scene_3d(
        pose_a_focus=(0.385, 0.035),
        pose_b_focus=(0.430, 0.075),
        z_flange=0.318,
    )
log_metric("removed_cloths", removed_cloths)
{"removed_cloths": removed_cloths, "scene_3d": scene_3d}
""",
    ),
    (
        "03_pick_and_place_tennis_ball_policy",
        """
obs_center = move_to_overhead_scan(x_focus=0.395, y_focus=0.030, z_flange=0.312, pitch_deg=7.5)
q_c = env.arm.read_state_7d()[:6].copy()
f_c = env.cameras.latest_all()["wrist"]
wh, ww = f_c.shape[:2]
b_c = (obs_center["cameras"]["wrist"] or {}).get("tennis_ball")
if b_c is None:
    raise RuntimeError("Tennis ball still not visible after cloth clearing policy")
uc, vc = float(b_c["center_uv"][0]), float(b_c["center_uv"][1])
p_eq = calib.wrist_pixel_to_plane_3d((uc, vc), q_c, 0.038, image_size=(ww, wh))
p_up = calib.wrist_pixel_to_plane_3d((uc, max(10.0, vc - 110.0)), q_c, 0.038, image_size=(ww, wh))
p_dn = calib.wrist_pixel_to_plane_3d((uc, min(float(wh - 10), vc + 110.0)), q_c, 0.038, image_size=(ww, wh))
d_xy = p_dn[:2] - p_up[:2]
corridor_yaw = ((math.atan2(-float(d_xy[0]), float(d_xy[1])) + 0.5 * math.pi) % math.pi) - 0.5 * math.pi

bx, by = float(p_eq[0]), float(p_eq[1])
z_tbl = calib.table_z_at(bx, by)
place_xy = (0.285, -0.195)
pick_res = {}
for dx, dy in [(0.0, 0.0), (0.0055, 0.0), (-0.0055, 0.0), (0.0, 0.0055), (0.0, -0.0055)]:
    pick_res = pick_and_place_tennis_ball(
        ball_x=bx + dx,
        ball_y=by + dy,
        ball_z=z_tbl + 0.022,
        place_x=place_xy[0],
        place_y=place_xy[1],
        yaw_rad=corridor_yaw,
        safe_transit_z=0.172,
        squeeze_width_m=0.038,
    )
    if pick_res.get("holding_ball"):
        break
log_metric("ball_retrieved", bool(pick_res.get("holding_ball")))
pick_res
""",
    ),
    (
        "04_verify_and_park",
        """
final_obs = move_to_overhead_scan(x_focus=0.28, y_focus=-0.10, z_flange=0.318)
park_state = park_arm()
{"park_state": park_state, "final_fixed_d455": final_obs["cameras"].get("fixed_d455")}
""",
    ),
)


def _create_live_session(
    can_port: str,
    run_dir: Path,
    calib_path: str | None,
    speed_percent: int,
) -> tuple[PiperPolicyArm, ThreeCameraRig, CaPRunRecorder, PiperCodePolicyEnv]:
    calib = PiperHCalibration.load(calib_path)
    recorder = CaPRunRecorder(run_dir=run_dir)
    cameras = ThreeCameraRig(DEFAULT_THREE_CAMERA_SPECS)
    cameras.start()
    recorder.log_event("cameras_started", {"devices": cameras.device_summary()})

    arm = PiperPolicyArm(
        can_port=can_port,
        calib=calib,
        speed_percent=speed_percent,
        telemetry_hook=lambda q, c, f, t, phase: recorder.record_telemetry_tick(
            joints_7d=q,
            cmd_7d=c,
            flange_pose6=f,
            tcp_xyz=t,
            phase=phase,
        ),
    )
    try:
        arm.connect_and_enable()
    except Exception:
        cameras.stop()
        recorder.close()
        raise

    recorder.log_event("arm_enabled", arm.snapshot_dict())
    recorder.start_continuous_video(
        get_camera_frames=cameras.latest_all,
        get_robot_snapshot=arm.snapshot_dict,
    )
    env = PiperCodePolicyEnv(arm=arm, cameras=cameras, recorder=recorder, calib=calib)
    return arm, cameras, recorder, env


def _default_run_dir() -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    repo_root = Path(__file__).resolve().parents[1]
    return repo_root / "logs" / f"cap_piper_tennis_{stamp}"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Piper 3-camera Code-as-Policy tennis ball finder")
    sub = parser.add_subparsers(dest="mode", required=True)

    p_daemon = sub.add_parser("daemon", help="Start persistent CaP hardware + recording daemon")
    p_daemon.add_argument("--can-port", default="can1")
    p_daemon.add_argument("--socket", default=DEFAULT_SOCKET_PATH)
    p_daemon.add_argument("--run-dir", default=None)
    p_daemon.add_argument("--calib", default="/home/yimo/projects/rua-playground/calibration.json")
    p_daemon.add_argument("--speed", type=int, default=36)

    p_auto = sub.add_parser("autonomous", help="Run full autonomous CaP program and exit")
    p_auto.add_argument("--can-port", default="can1")
    p_auto.add_argument("--run-dir", default=None)
    p_auto.add_argument("--calib", default="/home/yimo/projects/rua-playground/calibration.json")
    p_auto.add_argument("--speed", type=int, default=36)

    p_exec = sub.add_parser("exec", help="Submit one Python policy code block to running daemon")
    p_exec.add_argument("--socket", default=DEFAULT_SOCKET_PATH)
    p_exec.add_argument("--step", required=True, help="Step name for intermediate recording")
    p_exec.add_argument("--code", default=None, help="Inline Python policy code")
    p_exec.add_argument("--code-file", default=None, help="Path to Python policy code file")
    p_exec.add_argument("--timeout", type=float, default=120.0)

    p_ping = sub.add_parser("ping", help="Check running daemon status")
    p_ping.add_argument("--socket", default=DEFAULT_SOCKET_PATH)

    p_stop = sub.add_parser("shutdown", help="Stop daemon and finalize MP4/NPZ recordings")
    p_stop.add_argument("--socket", default=DEFAULT_SOCKET_PATH)

    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.mode == "ping":
        resp = send_daemon_request(args.socket, {"cmd": "ping"}, timeout_s=5.0)
        print(json.dumps(resp, indent=2, ensure_ascii=False))
        return 0 if resp.get("ok") else 1

    if args.mode == "shutdown":
        resp = send_daemon_request(args.socket, {"cmd": "shutdown"}, timeout_s=15.0)
        print(json.dumps(resp, indent=2, ensure_ascii=False))
        return 0 if resp.get("ok") else 1

    if args.mode == "exec":
        if args.code_file:
            code_src = Path(args.code_file).read_text(encoding="utf-8")
        elif args.code:
            code_src = str(args.code)
        else:
            code_src = sys.stdin.read()
        resp = send_daemon_request(
            args.socket,
            {"cmd": "exec", "step_name": args.step, "code": code_src},
            timeout_s=float(args.timeout),
        )
        print(json.dumps(resp, indent=2, ensure_ascii=False))
        return 0 if resp.get("ok") else 1

    run_dir = Path(args.run_dir) if args.run_dir else _default_run_dir()
    arm, cameras, recorder, env = _create_live_session(
        can_port=args.can_port,
        run_dir=run_dir,
        calib_path=args.calib,
        speed_percent=args.speed,
    )
    print(f"[CaP] Recording intermediate data to: {run_dir}", flush=True)
    try:
        if args.mode == "daemon":
            print(f"[CaP] Serving persistent Code-as-Policy daemon on {args.socket}", flush=True)
            serve_policy_daemon(env, args.socket)
            return 0

        for step_name, code_block in AUTONOMOUS_CAP_STEPS:
            res: dict[str, Any] = env.execute_policy(step_name, code_block)
            print(json.dumps(res, indent=2, ensure_ascii=False), flush=True)
            if res["status"] != "ok":
                return 1
        return 0
    finally:
        recorder.close()
        cameras.stop()
        arm.close()
        print(f"[CaP] Finalized all videos & telemetry at: {run_dir}", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
