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

VIDEO_MEMORY_SYSTEM_PROMPT = """
You answer questions about a video memory built only from camera frames.

Use the video memory skills. Call `retrieve_and_look` with the question, then answer from the returned frames. Lookup fuses keyword search with text and image vectors. Call `search_memory` and `look_frames` when you need another pass. Do not invent objects that the frames do not show. If the library is still empty, say the memory is still building.

Do not use coordinates, lidar, or odometry. Times are seconds from the start of the recording, taken from frame ids.
Keep answers short. Answer from the frames, not from a stored caption.
"""
