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

"""Render a ``record.py`` recording to an mp4 with one of sim2's camera renderers, a camera chasing the M20: ``--renderer mujoco`` (MuJoCo Filament, the simplified scene), ``usdcam`` (the scene's textured original, ``--environment``) or ``both`` side by side. The camera trails the robot's body at ``--offset`` (in the body's heading frame), looking at it; frames are the recording's world states, one per video frame. Needs ffmpeg and a GPU context (EGL on Linux for MuJoCo)."""

from __future__ import annotations

import argparse
import json
import pickle
import subprocess
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.m20_sim2.blueprints.m20_sim2 import M20CamerasConfig
from dimos.m20_sim2.modules.robot import M20_LOOK
from dimos.m20_sim2.scenes.modules.aic_loop import AIC_LOOP_LOOKS, AicLoop
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20 import constants
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers import mujoco_native
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer
from dimos.sim2.state import ORIENTATION, POSITION, body_rows
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.pxr import open_stage

logger = setup_logger()


def look_at(eye: NDArray[np.float64], target: NDArray[np.float64]) -> NDArray[np.float64]:
    """The optical frame (x right, y down, z forward) of a camera at ``eye`` looking at ``target``."""
    forward = target - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    return np.stack([right, -up, forward], axis=1)


class ChaseRenderer(mujoco_native._NativeMujocoRenderer):
    """Pim's native renderer with its one camera placed by hand each frame."""

    # Where the camera is and what it looks at, set before each frame.
    eye: NDArray[np.float64]
    target: NDArray[np.float64]

    def _set_cameras(self, sample: WorldState, camera_ids: tuple[str, ...]) -> None:
        self.geometry.set_poses(sample)
        camera = self._camera_ids[camera_ids[0]]
        self.geometry.model.cam_pos[camera] = self.eye
        self.geometry.model.cam_quat[camera] = Rotation.from_matrix(
            look_at(self.eye, self.target) @ np.diag([1, -1, -1])
        ).as_quat(scalar_first=True)
        mujoco.mj_camlight(self.geometry.model, self.geometry.data)  # type: ignore[attr-defined]  # MuJoCo 4.0


class ChaseUsdcamRenderer(UsdcamRenderer):
    """The usdcam renderer with its one camera placed by hand each frame, the chased robot drawn."""

    # Set before every draw.
    eye: NDArray[np.float64]
    target: NDArray[np.float64]

    def _optical(self, name: str, poses: list[NDArray[np.float64]]) -> NDArray[np.float64]:
        optical = np.eye(4)
        optical[:3, :3] = look_at(self.eye, self.target)
        optical[:3, 3] = self.eye
        return optical


def _caption(frame: NDArray[np.uint8], lines: list[str]) -> None:
    import cv2

    for k, text in enumerate(lines):
        y = 26 + 26 * k
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(
            frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA
        )


def main() -> None:
    import cv2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("out")
    parser.add_argument(
        "--body",
        default=f"{AicLoop.mounts.robot_open.name}/{constants.BASE_FRAME}",
        help="the body the camera chases",
    )
    parser.add_argument("--caption", default="", help="default: names the physics and the renderer")
    parser.add_argument(
        "--plain", action="store_true", help="no text on the frames (label them afterwards)"
    )
    parser.add_argument(
        "--offset",
        nargs=3,
        type=float,
        default=[-3.2, -1.6, 1.6],
        help="the camera's place from the body (m, in its heading frame): behind, to its right, above",
    )
    parser.add_argument(
        "--focal", type=float, default=0.75, help="the focal length, as a share of the width"
    )
    parser.add_argument(
        "--follow",
        type=float,
        default=0.1,
        help="how much of the way to the body the aim moves each frame (0..1; lower is smoother)",
    )
    parser.add_argument(
        "--turn",
        type=float,
        default=0.05,
        help="how much of the turn to the body's heading the camera makes each frame (0..1; lower is smoother)",
    )
    parser.add_argument(
        "--aim-height", type=float, default=0.1, help="how far above the body the camera aims (m)"
    )
    parser.add_argument("--width", type=int, default=1280, help="the video's size (px)")
    parser.add_argument("--height", type=int, default=720, help="the video's size (px)")
    parser.add_argument(
        "--fps", type=float, default=0.0, help="frames a second (0: the rate it was recorded at)"
    )
    parser.add_argument("--renderer", choices=("mujoco", "usdcam", "both"), default="mujoco")
    parser.add_argument(
        "--environment",
        default=str(AIC_LOOP_LOOKS.expanduser()),
        help="usdcam: the USD drawn in place of the scene's own (its textured original); '' keeps the scene's",
    )
    parser.add_argument("--look", default="{}", help="usdcam: Look fields as JSON")
    parser.add_argument(
        "--dome-lux",
        type=float,
        default=M20CamerasConfig.model_fields["dome_lux"].default,
        help="the image-based light a USD dome of intensity 1 gives (the camera renderer module's)",
    )
    parser.add_argument("--frames", type=int, default=0, help="only the first N frames (0: all)")
    parser.add_argument(
        "--png", default="", help="also save every Nth frame as <png><n>.png (N = --png-every)"
    )
    parser.add_argument("--png-every", type=int, default=90)
    args = parser.parse_args()

    recording: dict[str, Any] = pickle.load(open(args.recording, "rb"))
    width, height = args.width, args.height
    fps = args.fps or recording.get("hz") or parser.error("the recording has no rate: give --fps")
    view = CameraConfig(
        args.body,
        hz=fps,
        width=width,
        height=height,
        fx=args.focal * width,
        fy=args.focal * width,
        cx=width / 2,
        cy=height / 2,
        depth=False,
    )
    if not any(prim.GetName() == M20_LOOK for prim in open_stage(recording["usd"]).Traverse()):
        parser.error("the recording's M20 has no textured look: record it with RobotCameras=on")
    scene = UsdModel.from_layer(recording["usd"])
    renderers: dict[str, Any] = {}
    if args.renderer in ("mujoco", "both"):
        renderers["MuJoCo Filament"] = ChaseRenderer(dome_lux=args.dome_lux)
    if args.renderer in ("usdcam", "both"):
        renderers["usdcam"] = ChaseUsdcamRenderer(
            environment=args.environment or None,
            look=json.loads(args.look),
            hide_camera_bodies=False,
        )
    for renderer in renderers.values():
        renderer.load(scene, (view,))
    video_width = width * len(renderers)
    caption = args.caption or (
        f"M20 in sim2 (Pim's MuJoCo physics + {' | '.join(renderers)} renderer), AIC loop"
    )
    states = [WorldState.lcm_decode(b) for b in recording["states"]]
    if args.frames:
        states = states[: args.frames]
    commands = recording.get("commands", [])
    ffmpeg = subprocess.Popen(
        [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{video_width}x{height}",
            "-r",
            str(fps),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "20",
            "-preset",
            "medium",
            args.out,
        ],
        stdin=subprocess.PIPE,
    )
    assert ffmpeg.stdin is not None
    smooth_target = smooth_yaw = None
    start = states[0].header.time_ns
    for n, state in enumerate(states):
        ids = list(state.body_ids)
        row = body_rows(state)[ids.index(args.body)]
        where, heading = row[POSITION], Rotation.from_quat(row[ORIENTATION]).as_euler("xyz")[2]
        smooth_target = (
            where
            if smooth_target is None
            else (1 - args.follow) * smooth_target + args.follow * where
        )
        if smooth_yaw is None:
            smooth_yaw = heading
        smooth_yaw += args.turn * np.angle(np.exp(1j * (heading - smooth_yaw)))
        views = []
        for renderer in renderers.values():
            renderer.target = smooth_target + np.array([0, 0, args.aim_height])
            renderer.eye = smooth_target + Rotation.from_euler("z", smooth_yaw).apply(args.offset)
            view_frame = np.ascontiguousarray(
                renderer.render(state, (args.body,))[args.body][0]
            ).copy()
            views.append(view_frame)
        frame = np.ascontiguousarray(np.hstack(views))
        now_ns = state.header.time_ns
        command = [c for c in commands if c[0] <= now_ns]
        said = (
            f"cmd_vel vx={command[-1][1]:.1f} m/s wz={command[-1][2]:.2f} rad/s"
            if command
            else "standing"
        )
        if not args.plain:
            _caption(frame, [caption, f"t {(now_ns - start) / 1e9:5.1f} s   {said}"])
        ffmpeg.stdin.write(frame.tobytes())
        if args.png and n % args.png_every == 0:
            cv2.imwrite(f"{args.png}{n:05d}.png", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
    ffmpeg.stdin.close()
    ffmpeg.wait()
    for renderer in renderers.values():
        renderer.close()
    logger.info("rendered", frames=len(states), out=args.out)


if __name__ == "__main__":
    main()
