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

"""sim2's world_msgs: importing world_msgs.<Type> builds it from packages/dimos-sim2/msgs/world_msgs/<Type>.lcm at import time (lcm-loader, cached on disk), so no generated .py is ever written."""

from lcm_loader import register

from dimos.constants import DIMOS_PROJECT_ROOT

# The definitions sit next to the Python project, in msgs/ of the checkout.
register(__name__, DIMOS_PROJECT_ROOT / "packages/dimos-sim2/msgs/world_msgs", style="dimos")
# A package without an __init__.py: world_msgs.<Type> imports through lcm-loader's finder.
__path__: list[str] = []
