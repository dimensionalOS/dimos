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

"""Fixed values sim2 needs from outside it."""

import numpy as np

# macOS <sys/event.h> kqueue timer flags (Python's select module has neither): the timer's data is in nanoseconds.
KQ_NOTE_NSECONDS = 0x4
# macOS <sys/event.h>: the timer is never coalesced with others.
KQ_NOTE_CRITICAL = 0x20
# Bytes per pixel of the 8-bit RGB images the usdcam worker writes (its RGB_BYTES).
RGB_BYTES = 3
# How far an orientation quaternion's length may be from 1: 16 float32 rounding steps, a margin for poses from float32 code (sim2's own float64 poses are ~1e-15 off).
UNIT_QUATERNION_TOLERANCE = 16 * float(np.finfo(np.float32).eps)
