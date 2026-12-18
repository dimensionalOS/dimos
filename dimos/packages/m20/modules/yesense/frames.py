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
"""The Yesense's USD and the name of its frame, which its sim twin carries and the M20's real Yesense driver is given."""

from pathlib import Path

YESENSE_USD_PATH = Path(__file__).parent / "assets" / "yesense.usda"
# Its frame by the name the real Yesense stamps its samples with, under its mount's name.
YESENSE_FRAMES = {"imu_link": "yesense/imu_link"}
