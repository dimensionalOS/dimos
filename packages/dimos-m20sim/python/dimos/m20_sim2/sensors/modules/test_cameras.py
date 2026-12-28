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

from dimos.m20_sim2.sensors.modules.cameras import m20_camera
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.projection import ACQUIRED, property_row
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.sampling import Acquisition


def test_a_render_slower_than_the_camera_rate_is_still_published(mocker, request):
    camera = CameraRenderModule(renderer=MujocoRenderer, cameras=("front",))
    request.addfinalizer(camera.stop)
    config = m20_camera(64, 36, hz=10, frame_id="front_camera_optical")
    camera._cameras["front"] = config
    camera._sampling["front"] = Acquisition(config.hz)
    camera.renderer = mocker.Mock()
    camera.renderer.render.return_value = {"front": (None, None)}
    output = mocker.Mock()
    camera._outputs["front"] = (None, None, output)
    camera._publication_rates["front"] = mocker.Mock()
    camera._counts["front"] = 0
    clock = mocker.patch("dimos.sim2.sensors.camera.modules.render_module.time")
    # acquired at 100 s, rendered by 100.5 s: five camera periods late
    clock.time.side_effect = [100.0, 100.5]
    clock.monotonic.return_value = 10.0
    sample = WorldState(
        header=SampleHeader(clock_id="test", time_ns=0),
        cbor_observations_length=1,
        cbor_observations=[property_row("world", ACQUIRED, 100_000_000_000)],
    )
    camera.acquire(sample)
    assert camera.renderer.render.call_count == 1
    assert camera.statistics()["stale_images"] == 0
    assert output.publish.call_count == 1
    assert output.publish.call_args.args[0].ts == 100.0
