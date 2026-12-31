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

"""Render a ``record.py`` recording to an mp4 with one of sim2's camera renderers, a camera chasing the M20: ``--renderer mujoco`` (MuJoCo Filament, the simplified scene), ``usdcam`` (the scene's textured original, ``--environment``) or ``both`` side by side. The camera trails the robot's body at ``--offset`` (in the body's heading frame), looking at it; frames are the recording's world states, one per video frame. Needs a GPU context (EGL on Linux for MuJoCo)."""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from fractions import Fraction
import json
from pathlib import Path
from typing import Any, Literal, get_args

import av
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, Field
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2 import M20CamerasConfig
from dimos.robot.deeprobotics.m20.sim2.modules.robot import M20_LOOK
from dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop import AIC_LOOP_LOOKS, AicLoop
from dimos.robot.deeprobotics.m20.sim2.video.record import load_recording
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.camera.config import USD_FROM_OPTICAL, CameraConfig
from dimos.sim2.sensors.camera.renderers import mujoco_native
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderSettings
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer, _Mount, transform
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows, measured_ns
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

    def _camera_view(
        self, scene: UsdModel, camera: CameraConfig
    ) -> tuple[str | None, NDArray[np.float64]]:
        # Placed by hand each frame, not from a USD Camera prim.
        return None, np.eye(4)

    def _set_cameras(self, sample: WorldState, camera_ids: tuple[str, ...]) -> None:
        self.geometry.set_poses(sample)
        camera = self._camera_ids[camera_ids[0]]
        self.geometry.model.cam_pos[camera] = self.eye
        self.geometry.model.cam_quat[camera] = Rotation.from_matrix(
            look_at(self.eye, self.target) @ np.diag([1, -1, -1])
        ).as_quat(scalar_first=True)
        mujoco.mj_camlight(self.geometry.model, self.geometry.data)


class ChaseUsdcamRenderer(UsdcamRenderer):
    """The usdcam renderer with its one camera placed by hand each frame, the chased robot drawn."""

    # Set before every draw.
    eye: NDArray[np.float64]
    target: NDArray[np.float64]

    def _mount(
        self,
        pxr: Any,
        stage: Any,
        frames: dict[str, str],
        index: dict[str, int],
        transforms: Any,
        camera: CameraConfig,
    ) -> _Mount:
        # In the world, not on a USD Camera prim: _view places it each frame.
        return _Mount(None, Transform.identity().to_matrix())

    def _view(self, name: str, poses: list[NDArray[np.float64]]) -> NDArray[np.float64]:
        """The chase camera's world-from-USD-camera pose, placed by hand rather than from its mount."""
        return transform(look_at(self.eye, self.target) @ USD_FROM_OPTICAL.T, self.eye)


def _caption(frame: NDArray[np.uint8], lines: list[str], config: RenderConfig) -> None:
    """``lines`` at the frame's top left, white with a dark outline, each 1/caption_lines of its height."""
    from PIL import Image, ImageDraw, ImageFont

    if config.caption_font and not Path(config.caption_font).is_file():
        raise FileNotFoundError(
            f"caption font {config.caption_font} not found: give --caption-font a TrueType font, or none for Pillow's own"
        )

    def load(size: int) -> ImageFont.FreeTypeFont:
        if config.caption_font:
            return ImageFont.truetype(config.caption_font, size=size)
        font = ImageFont.load_default(size=size)
        assert isinstance(font, ImageFont.FreeTypeFont)
        return font

    line = round(frame.shape[0] / config.caption_lines)
    # The font size whose text (capitals and descenders, "Mg") fills a line less its spacing.
    probe = load(line)
    _, top, _, bottom = probe.getbbox("Mg")
    size = max(1, round(line * line / ((bottom - top) * config.caption_line_spacing)))
    font = load(size)
    image = Image.fromarray(frame)
    draw = ImageDraw.Draw(image)
    for line_index, text in enumerate(lines):
        draw.text(
            (line // 2, line * (line_index + 1)),
            text,
            font=font,
            fill=(255, 255, 255),
            anchor="ls",
            stroke_width=max(1, round(config.caption_outline * size)),
            stroke_fill=(0, 0, 0),
        )
    frame[...] = np.asarray(image)


class RenderConfig(BaseModel):
    """The renderer's defaults, each a command-line option."""

    body: str = Field(
        default=f"{AicLoop.mounts.robot_open.name}/{constants.BASE_FRAME}",
        description="the body the camera chases",
    )
    caption: str | None = Field(
        default=None,
        description="the first line of text on every frame (default: names the physics and the renderer)",
    )
    plain: bool = Field(default=False, description="no text on the frames (label them afterwards)")
    renderer: Literal["mujoco", "usdcam", "both"] = Field(
        default="mujoco",
        description="what draws the frames: MuJoCo Filament, usdcam, or both side by side",
    )
    environment: str = Field(
        default=AIC_LOOP_LOOKS,
        description="usdcam: the USD drawn in place of the scene's own (its textured original); '' keeps the scene's",
    )
    look: str = Field(default="{}", description="usdcam: Look fields as JSON")
    offset: list[float] = Field(
        default=[-3.2, -1.6, 1.6],
        description="the camera's place from the body (m, in its heading frame): behind, to its right, above",
    )
    focal: float = Field(default=0.75, description="the focal length, as a share of the width")
    follow: float = Field(
        default=0.1,
        description="how much of the way to the body the aim moves each frame (0..1; lower is smoother)",
    )
    turn: float = Field(
        default=0.05,
        description="how much of the turn to the body's heading the camera makes each frame (0..1; lower is smoother)",
    )
    aim_height: float = Field(default=0.1, description="how far above the body the camera aims (m)")
    width: int = Field(default=1280, description="the video's width (px)")
    height: int = Field(default=720, description="the video's height (px)")
    fps: float = Field(default=0.0, description="frames a second (0: the rate it was recorded at)")
    dome_lux: float = Field(
        default=M20CamerasConfig.model_fields["dome_lux"].default,
        description="the image-based light a USD dome of intensity 1 gives (the camera renderer module's)",
    )
    frames: int = Field(default=0, description="only the first N frames (0: all)")
    png: str = Field(
        default="", description="also save every Nth frame as <png><n>.png (N = --png-every)"
    )
    png_every: int = Field(default=90, description="frames between saved pngs")
    # The frame's height in caption lines: 28 gives 26 px lines at 720 p.
    caption_lines: int = Field(default=28, description="the frame's height in caption lines")
    # A caption line's height over its text's, the rest a gap between lines.
    caption_line_spacing: float = Field(
        default=1.25, description="a caption line's height over its text's"
    )
    # Wider reads better on a busy scene, narrower crowds the letters.
    caption_outline: float = Field(
        default=0.08, description="the caption's dark outline width, as a share of its font size"
    )
    # A TrueType file for a different look; empty is Pillow's built-in scalable sans (Aileron).
    caption_font: str = Field(
        default="", description="the caption's TrueType font file (empty: Pillow's built-in sans)"
    )
    # libx264's quality (constant rate factor; lower is better and bigger).
    crf: int = Field(
        default=20, description="libx264's constant rate factor (lower: better, bigger)"
    )
    # libx264's preset (slower presets make smaller files).
    preset: str = Field(default="medium", description="libx264's speed preset")


def main() -> None:
    from PIL import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("out")
    for name, value in RenderConfig():
        flag = f"--{name.replace('_', '-')}"
        field = RenderConfig.model_fields[name]
        if isinstance(value, bool):
            parser.add_argument(flag, action="store_true", help=field.description)
        elif isinstance(value, list):
            parser.add_argument(
                flag, type=float, nargs=len(value), default=value, help=field.description
            )
        else:
            choices = get_args(field.annotation) or None
            # A field with no default (None) is text: given or not, as --caption "" is an empty one.
            kind = str if value is None else type(value)
            parser.add_argument(
                flag,
                type=kind,
                default=value,
                choices=None if value is None else choices,
                help=field.description,
            )
    args = parser.parse_args()
    config = RenderConfig(**{name: getattr(args, name) for name in RenderConfig.model_fields})

    recording = load_recording(Path(args.recording))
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
    # held while traversed: a stage dropped mid-traverse expires its prims
    recorded = open_stage(recording["usd"])
    if not any(prim.GetName() == M20_LOOK for prim in recorded.Traverse()):
        parser.error("the recording's M20 has no textured look: record it with RobotCameras=on")
    scene = UsdModel.from_layer(recording["usd"])
    with ExitStack() as cleanup:
        renderers: dict[str, Any] = {}
        if args.renderer in ("mujoco", "both"):
            renderers["MuJoCo Filament"] = ChaseRenderer(
                MujocoRenderSettings(dome_lux=args.dome_lux)
            )
        if args.renderer in ("usdcam", "both"):
            renderers["usdcam"] = ChaseUsdcamRenderer(
                environment=args.environment or None,
                look=json.loads(args.look),
                hide_camera_bodies=False,
                # Each video frame is the state just sent.
                pipelined=False,
            )
        for renderer in renderers.values():
            # Closed however the render ends, a failed load or frame too.
            cleanup.callback(renderer.close)
            renderer.load(scene, (view,))
        video_width = width * len(renderers)
        caption = (
            args.caption
            if args.caption is not None
            else (
                f"M20 in sim2 (Pim's MuJoCo physics + {' | '.join(renderers)} renderer), AIC loop"
            )
        )
        states = [WorldState.lcm_decode(b) for b in recording["states"]]
        if args.frames:
            states = states[: args.frames]
        commands = recording.get("commands", [])
        video = cleanup.enter_context(av.open(args.out, "w"))
        rate = Fraction(fps).limit_denominator()
        stream = video.add_stream(
            "libx264",
            rate=rate,
            width=video_width,
            height=height,
            pix_fmt="yuv420p",
        )
        stream.options = {"crf": str(args.crf), "preset": args.preset}
        smooth_target = smooth_yaw = None
        start = measured_ns(states[0])
        slot = -1
        for frame_index, state in enumerate(states):
            ids = body_names(state)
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
            target = smooth_target + np.array([0, 0, args.aim_height])
            eye = smooth_target + Rotation.from_euler("z", smooth_yaw).apply(args.offset)
            views = []
            for renderer in renderers.values():
                renderer.target, renderer.eye = target, eye
                views.append(renderer.render(state, (args.body,))[args.body][0])
            # A new array, so the renderers' own buffers are never drawn on.
            frame = np.hstack(views)
            now_ns = measured_ns(state)
            command = [c for c in commands if c[0] <= now_ns]
            said = (
                f"cmd_vel vx={command[-1][1]:.1f} m/s wz={command[-1][2]:.2f} rad/s"
                if command
                else "standing"
            )
            if not args.plain:
                _caption(
                    frame,
                    [caption, f"t {(now_ns - start) / NS_PER_SECOND:5.1f} s   {said}"],
                    config,
                )
            encoded = av.VideoFrame.from_ndarray(frame, format="rgb24")
            # Each frame is shown at its state's time, so a gap in the recording holds the last frame rather than speeding playback up.
            slot = max(slot + 1, round(Fraction(now_ns - start, NS_PER_SECOND) * rate))
            encoded.pts = slot
            video.mux(stream.encode(encoded))
            if args.png and frame_index % args.png_every == 0:
                Image.fromarray(frame).save(f"{args.png}{frame_index:05d}.png")
        video.mux(stream.encode())
    logger.info("rendered", frames=len(states), out=args.out)


if __name__ == "__main__":
    main()
