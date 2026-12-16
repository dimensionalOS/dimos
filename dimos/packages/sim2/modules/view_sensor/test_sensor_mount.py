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


from pathlib import Path

import mujoco
import pytest

# linux-aarch64 has no usd-core wheel, and every scene here is a USD layer.
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount, mount_sensor
from dimos.packages.sim2.modules.view_sensor.world import compile_world
from dimos.packages.sim2.protocols.scene import usd_layer
from dimos.packages.sim2.protocols.sim import SimulatedRobot, compose_usds
from dimos.packages.sim2.tests.toy import TOY
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace

SCENE = Path(__file__).parent / "assets" / "scene.usda"
# The toy's base sits here in its own USD, so the dog's frame is offset by this much.
TOY_BASE = (9.0, 9.0, 9.0)


def test_sensors_mount_on_the_frames_the_world_has_and_nowhere_else() -> None:
    robot = UsdModel.from_file(TOY)
    dog_frame = (-TOY_BASE[0], -TOY_BASE[1], 1.0 - TOY_BASE[2])
    spots = {"overhead": (0.0, 0.0, 3.0), "dog": dog_frame}
    prims = "".join(
        f'def Xform "{name}" {{\ndouble3 xformOp:translate = {xyz}\n'
        f'uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for name, xyz in spots.items()
    )
    scene = SCENE.read_text().replace('def Scope "Geometry"', prims + 'def Scope "Geometry"', 1)
    # The overhead spot named as a frame, as a scene providing it as a mount names it.
    named = usd_with_frame_names(scene, "", {"scene/overhead": "scene/overhead"})
    world = compose_usds(
        [(named, None), (usd_under_namespace(robot.usd, "scene/dog"), "scene/dog")]
    )
    spec = compile_world(usd_layer(world), [SimulatedRobot("dog", robot)])
    mount_sensor(spec, SensorMount("camera", "dog/head", "dog/eye", fovy=42.0))
    mount_sensor(spec, SensorMount("camera", "overhead", "world/overhead", fovy=60.0))
    mount_sensor(spec, SensorMount("imu", "dog/base", "dog/imu"))
    with pytest.raises(ValueError, match="no site or body 'nowhere'"):
        mount_sensor(spec, SensorMount("imu", "nowhere", "nowhere"))
    model = spec.compile()

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert model.cam_fovy[model.camera("dog/eye").id] == 42.0
    assert data.cam("world/overhead").xpos.tolist() == pytest.approx([0, 0, 3])
    assert data.site("dog/imu").xpos.tolist() == pytest.approx(data.body("dog/base").xpos)
    assert model.nsensor == 0
