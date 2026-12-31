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

"""Writes tests/parity.rs's fixtures: pushers.usda's staged scene, a moved WorldState and the Python UsdcamRenderer's
own frame for it (run with the repo venv: python tests/fixtures/make_parity.py). UsdcamRenderer (the Python worker
driver this compares against) is deleted once this parity test is checked in, so this script only runs again from a
checkout before that deletion (or with it restored locally); regenerate these fixtures only if the staged scene or
pose math changes."""

import json
from pathlib import Path

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.interface import capture as capture_state
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer

HERE = Path(__file__).parent
# The pusher body the test camera rides, its prismatic sliders driven off rest so a wrong body_of mapping (usdcam's
# absolute USD paths vs WorldState's stripped ones) would freeze it at its USD rest pose instead: a real mismatch.
MOUNT = "world/world/right_mount/cartesian_pusher/base_link/carriage/tool/camera"
CAMERA = CameraConfig(
    "test_camera_optical",
    width=64,
    height=48,
    fx=50.0,
    fy=50.0,
    cx=32.0,
    cy=24.0,
    depth=False,
    usd_frame_id=f"{MOUNT}/view",
)
STEP_NS = 1_000_000


def main() -> None:
    world = UsdModel.from_file(
        Path(dimos.sim2.description.__file__).parent / "fixtures" / "pushers.usda"
    )
    backend = MujocoBackend()
    backend.load(world, STEP_NS)
    try:
        names = [
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_y",
        ]
        positions = [0.3, 0.15]
        # Sim2's motor profile sends all five JointCommand interfaces in one atomic action.
        backend.apply_action(
            [
                JointCommand(
                    joint_names_length=len(names),
                    joint_names=names,
                    interface_name=interface,
                    values_length=len(values),
                    values=values,
                )
                for interface, values in (
                    ("position", positions),
                    ("velocity", [0.0, 0.0]),
                    ("kp", [200.0, 200.0]),
                    ("kd", [20.0, 20.0]),
                    ("effort", [0.0, 0.0]),
                )
            ],
            [],
        )
        for _ in range(300):
            backend.step()
        state = capture_state(backend, 0, 0, scene_revision(world))
    finally:
        backend.close()

    # _stage() alone (no worker) for the pieces the native module's Config needs; load() (idempotent: same hash)
    # for a real render through the worker, which render() requires a running process for.
    renderer = UsdcamRenderer()
    usd, bodies, mounts = renderer._stage(world, (CAMERA,))
    mount = mounts[0]
    offset = [float(x) for row in mount.offset.tolist() for x in row]
    case = {
        "frame_id": CAMERA.frame_id,
        "width": CAMERA.width,
        "height": CAMERA.height,
        "fx": CAMERA.fx,
        "fy": CAMERA.fy,
        "cx": CAMERA.cx,
        "cy": CAMERA.cy,
        "bodies": list(bodies),
        "hidden": sorted({mount.body}) if mount.body is not None else [],
        "mount_body": -1 if mount.body is None else mount.body,
        "mount_offset": offset,
    }
    (HERE / "parity_case.json").write_text(json.dumps(case, indent=2))
    (HERE / "parity_scene.usda").write_text(usd.read_text())
    (HERE / "parity_state.lcm").write_bytes(state.lcm_encode())

    renderer.pipelined = (
        False  # this caller wants the image of the pose it just sent, not the one before.
    )
    renderer.load(world, (CAMERA,))
    images = renderer.render(state, (CAMERA.frame_id,))
    rgb, _ = images[CAMERA.frame_id]
    (HERE / "parity_python_frame.rgb").write_bytes(rgb.tobytes())
    renderer.close()
    print(f"wrote fixtures for a {CAMERA.width}x{CAMERA.height} frame, {len(bodies)} bodies")


if __name__ == "__main__":
    main()
