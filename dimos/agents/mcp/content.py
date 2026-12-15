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

"""How tool-result images cross MCP.

A skill's ``agent_encode`` gives chat-model content blocks, with images as OpenAI ``image_url``
blocks holding a base64 data URL (``Image.agent_encode``). On the wire McpServer sends standard
MCP ``image`` blocks (:func:`mcp_content`), and the Python ``Agent`` turns them back into
``image_url`` blocks for its chat model (:func:`image_url_block`).
"""

from __future__ import annotations

import json
import re
from typing import Any

_DATA_URL = re.compile(r"^data:(?P<mime>[^;,]+);base64,(?P<data>.*)$", re.DOTALL)


def image_url(data: str, mime_type: str) -> dict[str, Any]:
    """An OpenAI ``image_url`` block for base64 ``data`` of type ``mime_type``."""
    return {"type": "image_url", "image_url": {"url": f"data:{mime_type};base64,{data}"}}


def mcp_content(encoded: Any) -> list[dict[str, Any]]:
    """MCP content from what a skill result's ``agent_encode`` returned.

    A list of blocks keeps every block, except that an ``image_url`` block with a base64 data
    URL becomes an MCP ``image`` block. Anything else (a dict, a string) becomes one text block.
    """
    if not isinstance(encoded, list):
        text = encoded if isinstance(encoded, str) else json.dumps(encoded, default=str)
        return [{"type": "text", "text": text}]
    content = []
    for block in encoded:
        url = block.get("image_url", {}).get("url") if block.get("type") == "image_url" else None
        match = _DATA_URL.match(url) if isinstance(url, str) else None
        if match is None:
            content.append(block)
        else:
            content.append({"type": "image", "data": match["data"], "mimeType": match["mime"]})
    return content


def image_url_block(item: dict[str, Any]) -> dict[str, Any]:
    """An MCP ``image`` block as the ``image_url`` block chat models take; others as given."""
    if item.get("type") != "image" or "data" not in item:
        return item
    return image_url(item["data"], item.get("mimeType", "image/jpeg"))
