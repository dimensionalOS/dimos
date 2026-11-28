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

import pytest

from dimos.protocol.tf.frame_paths import check_frame_path


@pytest.mark.parametrize(
    "path,complaint",
    [
        ("go2/base_2", None),
        ("go2//base", "empty segment"),
        ("go2/2base", "starts with '2'"),
        ("go2/front-cam", "position 5 '-'"),
    ],
)
def test_a_frame_path_is_prim_names_joined_by_slashes(path: str, complaint: str | None) -> None:
    if complaint is None:
        check_frame_path(path, "the frame")
    else:
        with pytest.raises(ValueError, match=complaint):
            check_frame_path(path, "the frame")
