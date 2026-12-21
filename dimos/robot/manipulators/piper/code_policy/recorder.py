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

"""Continuous 3-camera video, 30Hz robot telemetry, and step-level Code-as-Policy recorder."""

from __future__ import annotations

from collections.abc import Callable, Mapping, Sequence
from datetime import datetime, timezone
from fractions import Fraction
import json
from pathlib import Path
import re
import threading
import time
from typing import Any

import av
import cv2
import numpy as np
from numpy.typing import NDArray

UInt8Image = NDArray[np.uint8]


def _slugify(name: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_-]+", "_", name.strip()).strip("_")
    return cleaned or "step"


def _write_rgb_jpeg(path: Path, rgb: UInt8Image, quality: int = 93) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok = cv2.imwrite(str(path), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise OSError(f"Failed to write JPEG image: {path}")


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


class _StreamingMp4Writer:
    """Incremental H.264 MP4 encoder writing frames directly to disk."""

    def __init__(self, path: Path, width: int, height: int, fps: int) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self.width = width
        self.height = height
        self.fps = max(1, int(fps))
        self.frame_count = 0
        self._container = av.open(str(path), mode="w")
        try:
            stream = self._container.add_stream(
                "libx264",
                rate=self.fps,
                options={"crf": "23", "preset": "ultrafast", "g": str(self.fps)},
            )
        except Exception:
            stream = self._container.add_stream("h264", rate=self.fps)
        stream.width = width
        stream.height = height
        stream.pix_fmt = "yuv420p"
        stream.time_base = Fraction(1, self.fps)
        self._stream = stream

    def write_rgb(self, rgb: UInt8Image) -> None:
        if rgb.shape[1] != self.width or rgb.shape[0] != self.height:
            rgb = cv2.resize(rgb, (self.width, self.height), interpolation=cv2.INTER_AREA)
        vf = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        vf.pts = self.frame_count
        vf.time_base = Fraction(1, self.fps)
        self.frame_count += 1
        for packet in self._stream.encode(vf):
            self._container.mux(packet)

    def close(self) -> None:
        for packet in self._stream.encode(None):
            self._container.mux(packet)
        self._container.close()


def compose_multiview_mosaic(
    frames: Mapping[str, UInt8Image],
    hud_lines: Sequence[str],
    tile_width: int = 640,
    tile_height: int = 360,
) -> UInt8Image:
    """Compose a 2x2 1280x720 RGB mosaic of wrist, fixed_d455, fixed_d435i, and telemetry HUD."""
    canvas = np.full((tile_height * 2, tile_width * 2, 3), 18, dtype=np.uint8)
    slots = [
        ("wrist", 0, 0),
        ("fixed_d455", 0, tile_width),
        ("fixed_d435i", tile_height, 0),
    ]
    for cam_name, y0, x0 in slots:
        img = frames.get(cam_name)
        if img is not None:
            resized = cv2.resize(img, (tile_width, tile_height), interpolation=cv2.INTER_AREA)
        else:
            resized = np.full((tile_height, tile_width, 3), 36, dtype=np.uint8)
        bgr_tile = cv2.cvtColor(resized, cv2.COLOR_RGB2BGR)
        cv2.rectangle(bgr_tile, (0, 0), (240, 28), (15, 15, 15), thickness=cv2.FILLED)
        cv2.putText(
            bgr_tile,
            cam_name,
            (8, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (100, 255, 180),
            2,
        )
        canvas[y0 : y0 + tile_height, x0 : x0 + tile_width] = cv2.cvtColor(
            bgr_tile, cv2.COLOR_BGR2RGB
        )

    hud_bgr = np.full((tile_height, tile_width, 3), 24, dtype=np.uint8)
    cv2.putText(
        hud_bgr,
        "Piper Code-as-Policy Telemetry",
        (16, 34),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (80, 220, 255),
        2,
    )
    for idx, line in enumerate(hud_lines[:10]):
        cv2.putText(
            hud_bgr,
            line[:66],
            (16, 72 + idx * 27),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (230, 230, 230),
            1,
        )
    canvas[tile_height : tile_height * 2, tile_width : tile_width * 2] = cv2.cvtColor(
        hud_bgr, cv2.COLOR_BGR2RGB
    )
    return canvas


class CaPRunRecorder:
    """Thread-safe intermediate data recorder for multi-camera Code-as-Policy execution."""

    def __init__(
        self,
        run_dir: str | Path,
        task_description: str = "Find and retrieve tennis ball from bin using Code-as-Policy",
        video_fps: int = 10,
    ) -> None:
        self.run_dir = Path(run_dir)
        self.steps_dir = self.run_dir / "steps"
        self.videos_dir = self.run_dir / "videos"
        self.telemetry_dir = self.run_dir / "telemetry"
        for directory in (self.steps_dir, self.videos_dir, self.telemetry_dir):
            directory.mkdir(parents=True, exist_ok=True)

        self.task_description = task_description
        self.video_fps = max(1, int(video_fps))
        self.started_utc = datetime.now(timezone.utc).isoformat()
        self.started_mono = time.monotonic()

        self._lock = threading.Lock()
        self._traj_file = (self.telemetry_dir / "trajectory.jsonl").open("a", encoding="utf-8")
        self._events_file = (self.run_dir / "events.jsonl").open("a", encoding="utf-8")

        self._step_counter = 0
        self._active_phase = "init"
        self._metrics: dict[str, Any] = {}
        self._step_summaries: list[dict[str, Any]] = []

        self._ts_list: list[float] = []
        self._joints_list: list[list[float]] = []
        self._cmd_list: list[list[float]] = []
        self._flange_list: list[list[float]] = []
        self._tcp_list: list[list[float]] = []

        self._video_writers: dict[str, _StreamingMp4Writer] = {}
        self._bg_stop = threading.Event()
        self._bg_thread: threading.Thread | None = None
        self._closed = False
        self._flush_summary_locked()

    def set_phase(self, phase: str) -> None:
        with self._lock:
            self._active_phase = phase

    def log_event(self, event_type: str, payload: dict[str, Any]) -> None:
        record = {
            "wall_utc": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": round(time.monotonic() - self.started_mono, 4),
            "event": event_type,
            **payload,
        }
        with self._lock:
            if self._closed:
                return
            self._events_file.write(json.dumps(record, ensure_ascii=False) + "\n")
            self._events_file.flush()

    def log_metric(self, key: str, value: Any) -> None:
        with self._lock:
            self._metrics[key] = value
            self._flush_summary_locked()
        self.log_event("metric", {"key": key, "value": value})

    def record_telemetry_tick(
        self,
        joints_7d: Sequence[float],
        cmd_7d: Sequence[float],
        flange_pose6: Sequence[float],
        tcp_xyz: Sequence[float],
        phase: str | None = None,
    ) -> None:
        """Append a single timestamped robot state sample immediately to trajectory.jsonl."""
        now_mono = time.monotonic()
        elapsed = now_mono - self.started_mono
        q_vals = [float(v) for v in joints_7d[:7]]
        c_vals = [float(v) for v in cmd_7d[:7]]
        f_vals = [float(v) for v in flange_pose6[:6]]
        t_vals = [float(v) for v in tcp_xyz[:3]]
        with self._lock:
            if self._closed:
                return
            cur_phase = phase or self._active_phase
            self._active_phase = cur_phase
            self._ts_list.append(elapsed)
            self._joints_list.append(q_vals)
            self._cmd_list.append(c_vals)
            self._flange_list.append(f_vals)
            self._tcp_list.append(t_vals)
            line = {
                "elapsed_s": round(elapsed, 4),
                "phase": cur_phase,
                "joints_7d": [round(v, 5) for v in q_vals],
                "cmd_7d": [round(v, 5) for v in c_vals],
                "flange_pose6": [round(v, 5) for v in f_vals],
                "tcp_xyz": [round(v, 5) for v in t_vals],
            }
            self._traj_file.write(json.dumps(line, ensure_ascii=False) + "\n")
            self._traj_file.flush()

    def start_continuous_video(
        self,
        get_camera_frames: Callable[[], dict[str, UInt8Image]],
        get_robot_snapshot: Callable[[], dict[str, Any]],
    ) -> None:
        """Start background continuous MP4 video recording across all 3 cameras + HUD mosaic."""
        if self._bg_thread is not None and self._bg_thread.is_alive():
            return
        self._bg_stop.clear()

        def _loop() -> None:
            dt = 1.0 / float(self.video_fps)
            next_tick = time.monotonic()
            tick_idx = 0
            while not self._bg_stop.is_set():
                now = time.monotonic()
                if now < next_tick:
                    time.sleep(min(0.01, next_tick - now))
                    continue
                next_tick = max(next_tick + dt, now)
                try:
                    frames = get_camera_frames()
                    snap = get_robot_snapshot()
                    self._encode_video_tick(
                        frames, snap, write_preview=(tick_idx % self.video_fps == 0)
                    )
                    tick_idx += 1
                except Exception:
                    continue

        self._bg_thread = threading.Thread(target=_loop, name="cap-video-recorder", daemon=True)
        self._bg_thread.start()

    def _encode_video_tick(
        self,
        frames: Mapping[str, UInt8Image],
        robot_snap: Mapping[str, Any],
        write_preview: bool = False,
    ) -> None:
        with self._lock:
            if self._closed:
                return
            step_num = self._step_counter
            phase = self._active_phase

        joints = robot_snap.get("joints_7d", [0.0] * 7)
        tcp = robot_snap.get("tcp_xyz", [0.0, 0.0, 0.0])
        hud_lines = [
            f"Elapsed: {time.monotonic() - self.started_mono:6.1f}s | Step: {step_num:02d}",
            f"Phase  : {phase}",
            f"TCP(mm): X={tcp[0] * 1000:6.1f} Y={tcp[1] * 1000:6.1f} Z={tcp[2] * 1000:6.1f}",
            f"Gripper: {joints[6] * 1000:5.1f} mm",
            "Joints (deg): " + " ".join(f"{np.degrees(v):5.1f}" for v in joints[:6]),
        ]
        mosaic = compose_multiview_mosaic(frames, hud_lines)

        with self._lock:
            if self._closed:
                return
            for cam_name, rgb in frames.items():
                writer = self._video_writers.get(cam_name)
                if writer is None:
                    h, w = rgb.shape[:2]
                    writer = _StreamingMp4Writer(
                        self.videos_dir / f"{cam_name}.mp4",
                        width=w,
                        height=h,
                        fps=self.video_fps,
                    )
                    self._video_writers[cam_name] = writer
                writer.write_rgb(rgb)

            mosaic_writer = self._video_writers.get("multiview_mosaic")
            if mosaic_writer is None:
                mh, mw = mosaic.shape[:2]
                mosaic_writer = _StreamingMp4Writer(
                    self.videos_dir / "multiview_mosaic.mp4",
                    width=mw,
                    height=mh,
                    fps=self.video_fps,
                )
                self._video_writers["multiview_mosaic"] = mosaic_writer
            mosaic_writer.write_rgb(mosaic)

        if write_preview:
            _write_rgb_jpeg(self.run_dir / "latest_mosaic.jpg", mosaic, quality=88)

    def record_policy_step(
        self,
        step_name: str,
        policy_code: str,
        status: str,
        stdout_text: str,
        return_value: Any,
        duration_s: float,
        state_before: dict[str, Any],
        state_after: dict[str, Any],
        frames_before: Mapping[str, UInt8Image],
        frames_after: Mapping[str, UInt8Image],
        annotated_frames: Mapping[str, UInt8Image],
        perception_data: dict[str, Any],
        error_text: str | None = None,
    ) -> Path:
        """Persist all intermediate artifacts of one Code-as-Policy execution step immediately."""
        with self._lock:
            self._step_counter += 1
            step_id = self._step_counter

        slug = _slugify(step_name)
        step_dir = self.steps_dir / f"step_{step_id:02d}_{slug}"
        step_dir.mkdir(parents=True, exist_ok=True)

        (step_dir / "policy_code.py").write_text(policy_code.rstrip() + "\n", encoding="utf-8")

        saved_images: dict[str, str] = {}
        for cam_name, img in frames_before.items():
            rel = f"{cam_name}_before.jpg"
            _write_rgb_jpeg(step_dir / rel, img)
            saved_images[f"{cam_name}_before"] = rel
        for cam_name, img in frames_after.items():
            rel = f"{cam_name}_after.jpg"
            _write_rgb_jpeg(step_dir / rel, img)
            saved_images[f"{cam_name}_after"] = rel
        for cam_name, img in annotated_frames.items():
            rel = f"{cam_name}_annotated.jpg"
            _write_rgb_jpeg(step_dir / rel, img)
            saved_images[f"{cam_name}_annotated"] = rel

        if annotated_frames:
            hud = [
                f"Step {step_id:02d}: {step_name} ({status})",
                f"Duration: {duration_s:.2f}s",
                f"Return: {str(return_value)[:58]}",
            ]
            step_mosaic = compose_multiview_mosaic(annotated_frames, hud)
            _write_rgb_jpeg(step_dir / "multiview_annotated.jpg", step_mosaic)
            saved_images["multiview_annotated"] = "multiview_annotated.jpg"

        step_payload: dict[str, Any] = {
            "step_id": step_id,
            "step_name": step_name,
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": round(time.monotonic() - self.started_mono, 4),
            "duration_s": round(duration_s, 4),
            "status": status,
            "policy_code_file": "policy_code.py",
            "stdout": stdout_text,
            "return_value": return_value,
            "error": error_text,
            "state_before": state_before,
            "state_after": state_after,
            "perception": perception_data,
            "images": saved_images,
        }
        _atomic_write_json(step_dir / "step_record.json", step_payload)

        with self._lock:
            self._step_summaries.append(
                {
                    "step_id": step_id,
                    "step_name": step_name,
                    "status": status,
                    "duration_s": round(duration_s, 3),
                    "dir": str(step_dir.relative_to(self.run_dir)),
                    "return_value": return_value,
                }
            )
            self._checkpoint_npz_locked()
            self._flush_summary_locked()

        self.log_event(
            "policy_step",
            {
                "step_id": step_id,
                "step_name": step_name,
                "status": status,
                "duration_s": round(duration_s, 3),
                "step_dir": str(step_dir.relative_to(self.run_dir)),
            },
        )
        return step_dir

    def _checkpoint_npz_locked(self) -> None:
        if not self._ts_list:
            return
        np.savez_compressed(
            self.telemetry_dir / "trajectory.npz",
            elapsed_s=np.asarray(self._ts_list, dtype=np.float64),
            joints_7d=np.asarray(self._joints_list, dtype=np.float32),
            cmd_7d=np.asarray(self._cmd_list, dtype=np.float32),
            flange_pose6=np.asarray(self._flange_list, dtype=np.float32),
            tcp_xyz=np.asarray(self._tcp_list, dtype=np.float32),
        )

    def _flush_summary_locked(self) -> None:
        summary = {
            "task": self.task_description,
            "started_utc": self.started_utc,
            "updated_utc": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": round(time.monotonic() - self.started_mono, 3),
            "num_steps": self._step_counter,
            "num_telemetry_samples": len(self._ts_list),
            "video_frame_counts": {k: w.frame_count for k, w in self._video_writers.items()},
            "metrics": dict(self._metrics),
            "steps": list(self._step_summaries),
        }
        _atomic_write_json(self.run_dir / "run_summary.json", summary)

    def close(self) -> None:
        self._bg_stop.set()
        if self._bg_thread is not None:
            self._bg_thread.join(timeout=3.0)
            self._bg_thread = None

        with self._lock:
            if self._closed:
                return
            self._checkpoint_npz_locked()
            for writer in self._video_writers.values():
                writer.close()
            self._flush_summary_locked()
            self._traj_file.close()
            self._events_file.close()
            self._closed = True
