# Copyright 2025-2026 Dimensional Inc.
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

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.protocol.service.spec import BaseConfig

DIMSIM_PORT = 8090
# Only in a source checkout. An installed package does not include DimSim.
DIMSIM_DIR = DIMOS_PROJECT_ROOT / "misc" / "DimSim"


class DimSimConfig(BaseConfig):
    scene: str = "apartment"
    port: int = DIMSIM_PORT
    headless: bool = True
    # Includes frontend build and browser startup on a cold checkout.
    ready_timeout: float = 300.0
    # From ready to the first odom on the stack's side; raise it on a slow zenoh network.
    first_odom_timeout: float = 30.0
