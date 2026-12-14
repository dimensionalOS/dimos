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

from dimos.agents.mcp.content import image_url, image_url_block, mcp_content


def test_image_url_blocks_cross_as_mcp_images_and_come_back() -> None:
    text = {"type": "text", "text": "a picture"}
    remote = {"type": "image_url", "image_url": {"url": "https://example.com/a.png"}}
    content = mcp_content([text, image_url("AAAA", "image/png"), remote])
    assert content == [text, {"type": "image", "data": "AAAA", "mimeType": "image/png"}, remote]
    assert [image_url_block(block) for block in content] == [
        text,
        image_url("AAAA", "image/png"),
        remote,
    ]


def test_a_result_that_is_not_a_block_list_crosses_as_text() -> None:
    assert mcp_content({"x": 1.0}) == [{"type": "text", "text": '{"x": 1.0}'}]
    assert mcp_content("done") == [{"type": "text", "text": "done"}]
