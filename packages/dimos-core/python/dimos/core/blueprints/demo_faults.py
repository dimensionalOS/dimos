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

"""A stack that fails on request: `dimos run demo-faults --faulty.exit-after 5`."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.modules.faults import Faulty, SlowStart, SlowStop, Ticker

# One worker per module, so a fault that takes a worker down takes one module with it.
demo_faults = autoconnect(
    Ticker.blueprint(),
    Faulty.blueprint(),
    SlowStop.blueprint(),
    SlowStart.blueprint(),
).global_config(n_workers=4)
