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

from typing import Protocol

from dimos.spec.utils import Spec


class VideoMemorySpec(Spec, Protocol):
    def library_snapshot(self) -> str: ...

    def search_memory(self, text: str, k: int = 0) -> str: ...

    def look_memory_frames(self, frame_ids: list[int] | None = None, k: int = 0) -> str: ...

    def frame_jpeg_b64(self, frame_id: int) -> str: ...

    def retrieve_question(self, question: str) -> str: ...
