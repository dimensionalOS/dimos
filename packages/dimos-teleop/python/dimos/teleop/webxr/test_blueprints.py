# Copyright 2026-2027 Dimensional Inc.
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

from dimos.teleop.webxr.blueprints import demo_pico_body_tracking
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.module import WebXRTeleopModule


def test_pico_body_tracking_demo_uses_single_required_webxr_module() -> None:
    modules = {atom.module for atom in demo_pico_body_tracking.solidify().blueprints}
    webxr = next(
        atom
        for atom in demo_pico_body_tracking.solidify().blueprints
        if atom.module is WebXRTeleopModule
    )
    assert modules == {WebXRTeleopModule}
    assert webxr.kwargs["body_tracking_mode"] == "required"
    assert (
        "body_tracking",
        BodyTrackingSnapshot,
    ) not in demo_pico_body_tracking.solidify().transport_map
