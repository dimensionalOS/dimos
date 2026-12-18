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

"""Resolve the actual G1 camera graph without starting modules or devices."""

import pytest

from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.pickup_worker import PickupWorker


@pytest.mark.parametrize("recording", ["on", "off"])
@pytest.mark.parametrize(
    "choices,prefix,camera",
    [
        ({"backend": "mujoco", "scene": "packing"}, "main/", "main/left_wrist_camera/simcamera"),
        (
            {"backend": "mujoco", "scene": "packing", "manipulation": "bottle"},
            "main/",
            "main/left_wrist_camera/simcamera",
        ),
        ({"backend": "real", "manipulation": "bottle"}, "", "left_wrist"),
        ({"backend": "real", "manipulation": "full"}, "", "left_wrist"),
    ],
)
def test_pickup_shares_the_recorded_wrist_streams(
    choices: dict[str, str], prefix: str, camera: str, recording: str
) -> None:
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={**choices, "policy": "sonic", "recording": recording}
    )
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    worker = atoms[prefix + "pickupworker"]
    assert worker.module is PickupWorker
    assert worker.module.dedicated_worker
    # DimOS autoconnect keys each channel by its remapped name and message type.
    for side in ("left", "right"):
        stream = f"{side}_wrist_image"
        endpoints = {
            (atom.name, port.name, port.direction)
            for atom in atoms.values()
            for port in atom.streams
            if port.type is Image
            and blueprint.remapping_map.get((atom.name, port.name), port.name) == prefix + stream
        }
        expected = {
            (camera.replace("left", side), "color_image", "out"),
            (worker.name, stream, "in"),
        }
        if recording == "on":
            expected.add((prefix + "g1sonicrecorder", stream, "in"))
        assert endpoints == expected
