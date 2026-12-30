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

from contextlib import ExitStack
from pathlib import Path
from queue import Queue
import time
import uuid

import av
import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.hardware.hardware_module import Mounts
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.cameras import (
    CALIBRATION_DIR,
    H264_ENCODERS,
    H264Settings,
    H264Stream,
    M20CameraRenderModule,
    M20CameraSim,
    m20_camera,
    scaled_bitrate_bps,
)
from dimos.sim2 import description
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.hardware import SimHardwareModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.state import named_world_state, unix_time
from dimos.utils.usd_utils.pxr import load_pxr


class CameraScene(SimHardwareModule):
    mounts = Mounts(front="world/world/left_mount/cartesian_pusher/base_link/carriage/tool/camera")


@pytest.mark.self_hosted
def test_a_frame_older_than_the_camera_period_is_still_published_as_h264(tmp_path, monkeypatch):
    # MuJoCo USD loads through load_pxr, so on Linux Drake loads before it.
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    world = UsdModel.from_file(Path(description.__file__).parent / "fixtures" / "pushers.usda")
    camera = m20_camera(CALIBRATION_DIR / "front_camera.yaml", 64, 36, hz=10, frame_id="view")
    blueprint = (
        autoconnect(
            CameraScene.blueprint(instance_name="scene", usd=world),
            M20CameraSim.attach(
                CameraScene.mounts.front, instance_name="front", sensor=camera
            ).remappings(
                [(M20CameraSim, port, f"front/{port}") for port in ("color_image", "camera_info")]
            ),
            M20CameraRenderModule.blueprint(renderer=MujocoRenderer, cameras=("front/front",)),
        )
        .global_config(
            viewer="none",
            transport="zenoh",
            n_workers=3,
            zenoh_domain="m20-camera-" + uuid.uuid4().hex,
        )
        .solidify()
    )
    deployed = ModuleCoordinator.build(
        blueprint, parsed_config=BlueprintConfigParser(blueprint).parse()
    )
    packets: Queue[CompressedVideo] = Queue()
    with ExitStack() as cleanup:
        cleanup.callback(deployed.stop)
        scene = compose_scene(
            [
                deployed.get_instance(descriptor.instance_name)
                for descriptor in deployed.list_modules()
                if "attached_to" in descriptor.rpc_names
            ]
        )
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, 2_000_000)
        observations = deployed.transports[("observations", WorldState)]
        cleanup.callback(observations.stop)
        color = deployed.transports[("front/color_image", CompressedVideo)]
        cleanup.callback(color.stop)
        cleanup.callback(color.subscribe(packets.put))
        # acquired five camera periods ago, as a render that slow would leave it
        acquired = time.time_ns() - round(5 * NS_PER_SECOND / camera.hz)
        observations.publish(
            named_world_state(
                WorldState(
                    header=SampleHeader(time_ns=0),
                    timestamp=unix_time(acquired),
                    model_revision=scene_revision(scene),
                ),
                list(backend.body_ids),
                backend.read_bodies(),
            )
        )
        packet = packets.get()
    assert packet.ts == pytest.approx(acquired / NS_PER_SECOND, abs=1e-6)
    # a keyframe a viewer decodes on its own
    (frame,) = av.CodecContext.create("h264", "r").decode(av.Packet(bytes(packet.data)))
    assert frame.to_ndarray(format="rgb24").shape == (36, 64, 3)


def _nal_types(packet: bytes) -> set[int]:
    return {packet[i + 3] & 0x1F for i in range(len(packet) - 3) if packet[i : i + 3] == b"\0\0\1"}


def _psnr(decoded: np.ndarray, original: np.ndarray) -> float:
    return float(
        10 * np.log10(255**2 / np.mean((decoded.astype(float) - original.astype(float)) ** 2))
    )


def _blank() -> Image:
    """A frame of the size the bitrate test encodes: NVENC refuses frames much smaller."""
    return Image.from_numpy(np.zeros((360, 640, 3), np.uint8), format=ImageFormat.RGB)


def _opens(encoder: str) -> bool:
    """Whether this machine opens ``encoder`` (a GPU's needs its hardware)."""
    stream = H264Stream(H264Settings(encoder=encoder), fps=10.0)
    try:
        stream.encode(_blank())
    except RuntimeError:
        return False
    stream.flush()
    return True


@pytest.mark.parametrize("encoder", H264_ENCODERS)
def test_h264_twin_sends_decodable_frames_at_its_bitrate_with_a_keyframe_a_second(encoder):
    if not _opens(encoder):
        pytest.skip(f"{encoder} does not open on this machine")
    stream = H264Stream(H264Settings(encoder=encoder), fps=10.0)
    # a textured scene panning right: smooth shapes with edges, as a rendered street has
    rng = np.random.default_rng(0)
    coarse = rng.integers(0, 256, (24, 64, 3)).astype(np.float32)
    scene = np.kron(coarse, np.ones((16, 16, 1), np.float32))
    scene = (scene + np.roll(scene, 8, axis=0) + np.roll(scene, 8, axis=1)) / 3
    frames = [
        np.ascontiguousarray(scene[:360, 4 * i : 4 * i + 640].astype(np.uint8)) for i in range(25)
    ]
    packets = [
        bytes(packet.data)
        for frame_index, frame in enumerate(frames)
        for packet in stream.encode(
            Image.from_numpy(frame, format=ImageFormat.RGB, ts=1_766_000_000.0 + frame_index / 10)
        )
    ]
    # A GPU encoder may still hold the last frames it was handed at once (a live stream's come a period apart).
    packets += [bytes(packet.data) for packet in stream.flush()]

    assert len(packets) == len(frames)
    # IDR (5) with its SPS (7) and PPS (8) on the first frame and then once a second
    keyframes = [i for i, packet in enumerate(packets) if {5, 7, 8} <= _nal_types(packet)]
    assert keyframes == [0, 10, 20]
    # frames get a share of the ~4 kB a frame the scaled rate allows (this easy pan needs less), not ~20 bytes
    assert np.median([len(packet) for packet in packets]) > 500
    assert sum(map(len, packets)) * 8 / 2.5 < 1.25 * scaled_bitrate_bps(640, 360, 10.0)
    # a viewer joining at the second keyframe decodes from there
    for start in (0, 10):
        decoder = av.CodecContext.create("h264", "r")
        decoded = [
            f.to_ndarray(format="rgb24")
            for p in packets[start:]
            for f in decoder.decode(av.Packet(p))
        ]
        assert len(decoded) == len(frames) - start
        # libx264's quality at this rate; a GPU encoder spends the same bits less well (VideoToolbox: ~22 dB here).
        if encoder == "libx264":
            assert (
                min(
                    _psnr(decoded_frame, original_frame)
                    for decoded_frame, original_frame in zip(decoded, frames[start:], strict=True)
                )
                > 30
            )


def test_m20_camera_takes_the_real_cameras_fisheye_calibration_at_its_size():
    calibration = CALIBRATION_DIR / "rear_camera.yaml"
    real = CameraInfo.from_yaml(str(calibration))
    camera = m20_camera(calibration, real.width // 3, real.height // 3, 10, "rear_camera_optical")
    assert (camera.fx, camera.cx, camera.fy, camera.cy) == pytest.approx(
        (real.K[0] / 3, real.K[2] / 3, real.K[4] / 3, real.K[5] / 3)
    )
    assert (camera.distortion_model, camera.distortion) == ("equidistant", tuple(real.D))
    # it sees the robot's own body near its lens, which contact shadows would darken the ground under
    assert dict(camera.look)["contactShadow"] == 0


def test_m20_camera_rejects_a_size_h264_cannot_encode():
    with pytest.raises(ValueError, match="even"):
        m20_camera(
            CALIBRATION_DIR / "front_camera.yaml", 63, 36, hz=10, frame_id="front_camera_optical"
        )


def test_buffered_h264_packets_keep_their_own_frames_stamps_and_flush_on_stop():
    # no zerolatency: libx264 holds frames back (lookahead, B-frames) and sends their packets later
    stream = H264Stream(H264Settings(encoder="libx264", low_latency=False), fps=10.0)
    rng = np.random.default_rng(0)
    stamps = [1_766_000_000.0 + index / 10 for index in range(12)]
    packets = [
        packet
        for stamp in stamps
        for packet in stream.encode(
            Image.from_numpy(
                rng.integers(0, 256, (36, 64, 3)).astype(np.uint8),
                format=ImageFormat.RGB,
                ts=stamp,
            )
        )
    ]
    held_back = len(stamps) - len(packets)
    sent = [packet.ts for packet in packets + stream.flush()]

    assert held_back > 0
    assert sorted(sent) == stamps


def test_with_no_encoder_forced_the_first_that_opens_encodes():
    stream = H264Stream(H264Settings(), fps=10.0)
    stream.encode(_blank())
    assert stream.encoder == next(encoder for encoder in H264_ENCODERS if _opens(encoder))
