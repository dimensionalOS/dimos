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

"""Real-hardware Piper-H CAN arm controller and 3-camera V4L2 capture rig."""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
import fcntl
import glob
from importlib import import_module
import math
import os
from pathlib import Path
import struct
import threading
import time
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    DATASET_HOME_JOINTS,
    PARK_JOINTS,
    PiperHCalibration,
    T_to_pose6,
    fk_T,
    pose6_to_T,
    solve_ik_bounded,
)

UInt8Image = NDArray[np.uint8]
FloatArray = NDArray[np.float64]

_VIDIOC_ENUM_FMT = 0xC0405602
_V4L2_BUF_TYPE_VIDEO_CAPTURE = 1

_SDK_PER_RAD = 180_000.0 / math.pi
_SDK_PER_M = 1_000_000.0
_CAN_CONTROL = 0x01
_MOVE_J = 0x01
_MIT_OFF = 0x00
_RESET = 0x02
_GRIPPER_ON = 0x01
_GRIPPER_OFF_CLEARED = 0x02

GRIPPER_OPEN_M = 0.068
GRIPPER_CLOTH_CLOSE_M = 0.004
GRIPPER_BALL_CLOSE_M = 0.036
DEFAULT_GRIPPER_EFFORT = 2400


@dataclass(frozen=True)
class CameraSpec:
    """Specification for one USB V4L2 RGB camera."""

    name: str
    role: str  # "wrist" or "fixed"
    usb_serial: str
    preferred_fourcc: str = "MJPG"
    width: int = 1280
    height: int = 720
    fps: int = 30
    explicit_device: str = ""


DEFAULT_THREE_CAMERA_SPECS: tuple[CameraSpec, ...] = (
    CameraSpec(
        name="wrist",
        role="wrist",
        usb_serial="CP0T963000Z7",
        preferred_fourcc="MJPG",
        width=1280,
        height=720,
        fps=30,
    ),
    CameraSpec(
        name="fixed_d455",
        role="fixed",
        usb_serial="262123065498",
        preferred_fourcc="YUYV",
        width=1280,
        height=720,
        fps=30,
    ),
    CameraSpec(
        name="fixed_d435i",
        role="fixed",
        usb_serial="261143062468",
        preferred_fourcc="YUYV",
        width=1280,
        height=720,
        fps=30,
    ),
)


def _enum_v4l2_fourccs(dev_path: str) -> list[str]:
    fourccs: list[str] = []
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return fourccs
    try:
        for idx in range(16):
            buf = bytearray(
                struct.pack("=III32sII12s", idx, _V4L2_BUF_TYPE_VIDEO_CAPTURE, 0, b"", 0, 0, b"")
            )
            try:
                fcntl.ioctl(fd, _VIDIOC_ENUM_FMT, buf)
                _, _, _, _, pixfmt, _, _ = struct.unpack("=III32sII12s", buf)
                fourccs.append(pixfmt.to_bytes(4, "little").decode("latin1").strip())
            except OSError:
                break
    finally:
        os.close(fd)
    return fourccs


def _usb_serial_for_video_sysfs(sys_video_dir: str) -> str | None:
    dev_link = Path(sys_video_dir) / "device"
    if not dev_link.exists():
        return None
    cur = Path(os.path.realpath(dev_link))
    for _ in range(7):
        serial_file = cur / "serial"
        if serial_file.is_file():
            try:
                return serial_file.read_text(encoding="utf-8", errors="ignore").strip()
            except OSError:
                return None
        if cur.parent == cur:
            break
        cur = cur.parent
    return None


def resolve_uvc_rgb_device(usb_serial: str, preferred_fourcc: str = "MJPG") -> str:
    """Resolve the RGB V4L2 `/dev/videoX` path matching a camera's USB serial number."""
    candidates: list[tuple[int, str, list[str]]] = []
    for sys_dir in sorted(glob.glob("/sys/class/video4linux/video*")):
        vname = os.path.basename(sys_dir)
        try:
            vnum = int(vname.replace("video", ""))
        except ValueError:
            continue
        serial = _usb_serial_for_video_sysfs(sys_dir)
        if usb_serial and serial != usb_serial:
            continue
        dev_path = f"/dev/{vname}"
        fourccs = _enum_v4l2_fourccs(dev_path)
        if any(f in fourccs for f in (preferred_fourcc, "MJPG", "YUYV")):
            candidates.append((vnum, dev_path, fourccs))

    if not candidates:
        raise RuntimeError(f"No RGB V4L2 node found for USB serial '{usb_serial}'")
    candidates.sort(key=lambda item: item[0])
    for _, dev_path, fourccs in candidates:
        if preferred_fourcc in fourccs:
            return dev_path
    return candidates[0][1]


class V4L2CameraStream:
    """Background V4L2 reader that continuously drains buffers to serve zero-lag RGB frames."""

    def __init__(self, spec: CameraSpec) -> None:
        self.spec = spec
        self.device_path = ""
        self._cap: cv2.VideoCapture | None = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._latest_rgb: UInt8Image | None = None
        self._latest_mono = 0.0
        self._frame_count = 0

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self.device_path = (
            self.spec.explicit_device.strip()
            if self.spec.explicit_device.strip()
            else resolve_uvc_rgb_device(self.spec.usb_serial, self.spec.preferred_fourcc)
        )
        cap = cv2.VideoCapture(self.device_path, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(
                f"Failed to open V4L2 camera '{self.spec.name}' at {self.device_path}"
            )
        if len(self.spec.preferred_fourcc) == 4:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.spec.preferred_fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.spec.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.spec.height)
        cap.set(cv2.CAP_PROP_FPS, self.spec.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self._cap = cap
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._loop,
            name=f"v4l2-{self.spec.name}",
            daemon=True,
        )
        self._thread.start()

    def _loop(self) -> None:
        assert self._cap is not None
        while not self._stop_event.is_set():
            ok, bgr = self._cap.read()
            if not ok or bgr is None:
                time.sleep(0.005)
                continue
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            now = time.monotonic()
            with self._lock:
                self._latest_rgb = rgb
                self._latest_mono = now
                self._frame_count += 1

    def grab_fresh(self, min_mono_ts: float = 0.0, timeout_s: float = 1.5) -> UInt8Image:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest_rgb is not None and self._latest_mono >= min_mono_ts:
                    return self._latest_rgb.copy()
            time.sleep(0.01)
        with self._lock:
            if self._latest_rgb is not None:
                return self._latest_rgb.copy()
        raise RuntimeError(f"Timed out waiting for fresh frame from camera '{self.spec.name}'")

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None


class ThreeCameraRig:
    """Synchronized 3-camera rig (1 wrist Orbbec + 2 fixed RealSense cameras)."""

    def __init__(self, specs: Sequence[CameraSpec] = DEFAULT_THREE_CAMERA_SPECS) -> None:
        self.specs = tuple(specs)
        self.streams: dict[str, V4L2CameraStream] = {
            s.name: V4L2CameraStream(s) for s in self.specs
        }

    def start(self) -> None:
        for stream in self.streams.values():
            stream.start()
        now = time.monotonic()
        for stream in self.streams.values():
            stream.grab_fresh(min_mono_ts=now, timeout_s=3.0)

    def capture_all(self, fresh_after_mono: float | None = None) -> dict[str, UInt8Image]:
        ts = time.monotonic() if fresh_after_mono is None else fresh_after_mono
        return {
            name: stream.grab_fresh(min_mono_ts=ts, timeout_s=0.6)
            for name, stream in self.streams.items()
        }

    def latest_all(self) -> dict[str, UInt8Image]:
        return {
            name: stream.grab_fresh(min_mono_ts=0.0, timeout_s=0.4)
            for name, stream in self.streams.items()
        }

    def device_summary(self) -> dict[str, str]:
        return {name: stream.device_path for name, stream in self.streams.items()}

    def stop(self) -> None:
        for stream in self.streams.values():
            stream.stop()


TelemetryHook = Callable[
    [Sequence[float], Sequence[float], Sequence[float], Sequence[float], str], None
]


class PiperPolicyArm:
    """Safe Piper-H CAN controller with smooth cosine interpolation and FK collision floor."""

    def __init__(
        self,
        can_port: str = "can1",
        calib: PiperHCalibration | None = None,
        speed_percent: int = 38,
        gripper_effort: int = DEFAULT_GRIPPER_EFFORT,
        telemetry_hook: TelemetryHook | None = None,
    ) -> None:
        self.can_port = can_port
        self.calib = calib or PiperHCalibration.load()
        self.speed_percent = max(10, min(80, int(speed_percent)))
        self.gripper_effort = int(gripper_effort)
        self.telemetry_hook = telemetry_hook

        self._sdk: Any = None
        self._lock = threading.Lock()
        self._last_cmd_7d: FloatArray | None = None

    def connect_and_enable(self) -> None:
        sys_flags = Path(f"/sys/class/net/{self.can_port}/flags")
        if not sys_flags.is_file() or not (
            int(sys_flags.read_text(encoding="utf-8").strip(), 16) & 0x1
        ):
            raise RuntimeError(f"CAN interface '{self.can_port}' is not UP")

        piper_mod = import_module("piper_sdk")
        sdk = piper_mod.C_PiperInterface_V2(can_name=self.can_port, judge_flag=False)
        sdk.ConnectPort()
        time.sleep(0.25)

        st = sdk.GetArmStatus().arm_status
        if st.arm_status != 0x00:
            sdk.MotionCtrl_1(_RESET, 0, 0)
            time.sleep(0.5)

        enabled = False
        for _ in range(50):
            if sdk.EnablePiper():
                enabled = True
                break
            time.sleep(0.05)
        if not enabled:
            sdk.DisconnectPort()
            raise RuntimeError(f"Failed to enable Piper motors on {self.can_port}")

        sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.speed_percent, _MIT_OFF)
        self._sdk = sdk
        cur = self.read_state_7d()
        self._last_cmd_7d = cur.copy()
        self._send_raw_joints(cur[:6])
        gap_um = max(0, round(float(cur[6]) * _SDK_PER_M))
        sdk.GripperCtrl(gap_um, self.gripper_effort, _GRIPPER_OFF_CLEARED, 0)
        sdk.GripperCtrl(gap_um, self.gripper_effort, _GRIPPER_ON, 0)
        time.sleep(0.15)

    def read_state_7d(self) -> FloatArray:
        """Return float64[7] = [joint1..joint6 (rad), gripper_width (m)]."""
        assert self._sdk is not None, "Arm not connected"
        with self._lock:
            jm = self._sdk.GetArmJointMsgs().joint_state
            gm = self._sdk.GetArmGripperMsgs().gripper_state
        joints = [float(getattr(jm, f"joint_{i}")) / _SDK_PER_RAD for i in range(1, 7)]
        grip_m = float(gm.grippers_angle) / _SDK_PER_M
        return np.array([*joints, grip_m], dtype=np.float64)

    def snapshot_dict(self) -> dict[str, Any]:
        q7 = self.read_state_7d()
        t_bf = fk_T(q7[:6])
        pose6 = T_to_pose6(t_bf)
        tcp = self.calib.tcp_position_from_joints(q7[:6])
        return {
            "joints_7d": [round(float(v), 5) for v in q7],
            "flange_pose6": [round(float(v), 5) for v in pose6],
            "tcp_xyz": [round(float(v), 5) for v in tcp],
            "tcp_height_above_table_m": round(self.calib.height_above_table(tcp), 5),
            "gripper_m": round(float(q7[6]), 5),
        }

    def _send_raw_joints(self, joints_6d: Sequence[float] | FloatArray) -> None:
        assert self._sdk is not None
        encoded = [round(float(angle) * _SDK_PER_RAD) for angle in joints_6d[:6]]
        with self._lock:
            self._sdk.JointCtrl(*encoded)

    def _send_raw_gripper(self, width_m: float, effort: int | None = None) -> None:
        assert self._sdk is not None
        clamped_m = max(0.0, min(0.070, float(width_m)))
        eff = self.gripper_effort if effort is None else int(effort)
        with self._lock:
            self._sdk.GripperCtrl(round(clamped_m * _SDK_PER_M), eff, _GRIPPER_ON, 0)

    def _emit_telemetry(self, measured_7d: FloatArray, cmd_7d: FloatArray, phase: str) -> None:
        if self.telemetry_hook is None:
            return
        pose6 = T_to_pose6(fk_T(measured_7d[:6]))
        tcp = self.calib.tcp_position_from_joints(measured_7d[:6])
        self.telemetry_hook(measured_7d, cmd_7d, pose6, tcp, phase)

    def move_joints_smooth(
        self,
        goal_joints_6d: Sequence[float] | FloatArray,
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        fps: float = 30.0,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_joints",
    ) -> FloatArray:
        """Cosine-interpolated joint trajectory with 30Hz telemetry and tabletop collision guard."""
        assert self._sdk is not None
        start_7d = self.read_state_7d()
        goal_6d = np.asarray(goal_joints_6d[:6], dtype=np.float64)
        target_grip = float(start_7d[6] if gripper_m is None else max(0.0, min(0.070, gripper_m)))
        goal_7d = np.array([*goal_6d, target_grip], dtype=np.float64)

        max_dq = float(np.max(np.abs(goal_6d - start_7d[:6])))
        dg = abs(target_grip - float(start_7d[6]))
        if max_dq < 0.012 and dg < 0.003:
            self._emit_telemetry(start_7d, goal_7d, phase)
            return start_7d

        eff_dur = max(0.75, float(duration_s) * min(1.3, max(0.35, max_dq / 0.95)))
        steps = max(15, round(eff_dur * fps))
        dt = 1.0 / fps

        with self._lock:
            self._sdk.MotionCtrl_2(_CAN_CONTROL, _MOVE_J, self.speed_percent, _MIT_OFF)

        prev_cmd = start_7d[:6].copy()
        for idx in range(1, steps + 1):
            t0 = time.monotonic()
            alpha = 0.5 * (1.0 - math.cos(math.pi * idx / steps))
            interp_7d = (1.0 - alpha) * start_7d + alpha * goal_7d
            cur_7d = self.read_state_7d()

            cmd_6d = np.clip(interp_7d[:6], prev_cmd - 0.10, prev_cmd + 0.10)
            cmd_6d = np.clip(cmd_6d, cur_7d[:6] - 0.24, cur_7d[:6] + 0.24)

            tcp_pred = self.calib.tcp_position_from_joints(cmd_6d)
            if (
                float(tcp_pred[0]) > 0.13
                and self.calib.height_above_table(tcp_pred) < min_tcp_clearance_m
            ):
                prev_tcp = self.calib.tcp_position_from_joints(prev_cmd)
                if self.calib.height_above_table(tcp_pred) < self.calib.height_above_table(
                    prev_tcp
                ):
                    raise RuntimeError(
                        f"[{phase}] Tabletop Z-floor guard triggered at predicted TCP={tcp_pred.tolist()}"
                    )

            self._send_raw_joints(cmd_6d)
            self._send_raw_gripper(float(interp_7d[6]))
            prev_cmd = cmd_6d.copy()
            sent_7d = np.array([*cmd_6d, float(interp_7d[6])], dtype=np.float64)
            self._last_cmd_7d = sent_7d
            self._emit_telemetry(cur_7d, sent_7d, phase)

            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

        settle_deadline = time.monotonic() + 1.1
        while time.monotonic() < settle_deadline:
            self._send_raw_joints(goal_6d)
            self._send_raw_gripper(target_grip)
            time.sleep(0.035)
            cur_7d = self.read_state_7d()
            self._emit_telemetry(cur_7d, goal_7d, f"{phase}_settle")
            if float(np.max(np.abs(cur_7d[:6] - goal_6d))) <= 0.025:
                break
        return self.read_state_7d()

    def move_flange_pose6(
        self,
        pose6: Sequence[float],
        gripper_m: float | None = None,
        duration_s: float = 2.4,
        min_tcp_clearance_m: float = 0.008,
        phase: str = "move_flange",
    ) -> FloatArray:
        """Validate flange pose, solve bounded IK, and execute smooth trajectory."""
        self.calib.validate_flange_pose6(
            pose6, min_tcp_clearance_m=min_tcp_clearance_m, label=phase
        )
        cur_7d = self.read_state_7d()
        q_sol = solve_ik_bounded(pose6_to_T(pose6), cur_7d[:6])
        if q_sol is None:
            raise RuntimeError(
                f"[{phase}] IK failed for flange pose6={[round(float(x), 4) for x in pose6]}"
            )
        return self.move_joints_smooth(
            q_sol,
            gripper_m=gripper_m,
            duration_s=duration_s,
            min_tcp_clearance_m=min_tcp_clearance_m,
            phase=phase,
        )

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
        """Move gripper fingertip TCP to (x_tcp, y_tcp, z_tcp) in base frame."""
        pose6 = self.calib.tcp_to_flange_pose6(
            x_tcp=x_tcp,
            y_tcp=y_tcp,
            z_tcp=z_tcp,
            yaw_rad=yaw_rad,
            pitch_rad=pitch_rad,
        )
        return self.move_flange_pose6(
            pose6,
            gripper_m=gripper_m,
            duration_s=duration_s,
            min_tcp_clearance_m=min_tcp_clearance_m,
            phase=phase,
        )

    def set_gripper(
        self,
        width_m: float,
        effort: int | None = None,
        hold_s: float = 0.55,
        phase: str = "gripper",
    ) -> FloatArray:
        """Command gripper width (0.0..0.070 m) and hold while streaming telemetry."""
        assert self._sdk is not None
        target = max(0.0, min(0.070, float(width_m)))
        eff = self.gripper_effort if effort is None else int(effort)
        steps = max(4, round(hold_s * 30.0))
        cur_7d = self.read_state_7d()
        hold_joints = cur_7d[:6].copy()
        for _ in range(steps):
            self._send_raw_joints(hold_joints)
            self._send_raw_gripper(target, effort=eff)
            time.sleep(1.0 / 30.0)
            cur_7d = self.read_state_7d()
            self._emit_telemetry(
                cur_7d,
                np.array([*hold_joints, target], dtype=np.float64),
                phase,
            )
        return self.read_state_7d()

    def park_safely(self) -> FloatArray:
        """Lift clear of any tabletop bin first, then fold smoothly to PARK_JOINTS."""
        cur = self.read_state_7d()
        t_cur = fk_T(cur[:6])
        if float(t_cur[0, 3]) > 0.14 and float(t_cur[2, 3]) < 0.28:
            self.move_joints_smooth(
                DATASET_HOME_JOINTS,
                gripper_m=GRIPPER_OPEN_M,
                duration_s=2.2,
                phase="safe_lift_home",
            )
        return self.move_joints_smooth(
            PARK_JOINTS,
            gripper_m=GRIPPER_OPEN_M,
            duration_s=2.6,
            phase="park",
        )

    def close(self) -> None:
        if self._sdk is not None:
            try:
                cur = self.read_state_7d()
                self._send_raw_joints(cur[:6])
            except Exception:
                pass
            try:
                self._sdk.DisconnectPort()
            except Exception:
                pass
            self._sdk = None
