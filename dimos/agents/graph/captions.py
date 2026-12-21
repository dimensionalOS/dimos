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

"""Keyframe captions for the live graph path (no moshi555 pack dependency)."""

from __future__ import annotations

import os
from pathlib import Path

DEFAULT_CAPTION_MODEL = "gpt-5.6-luna"
CAPTION_PROMPT = (
    "One short sentence caption of this robot RGB keyframe. "
    "Mention the room/area if clear, salient objects, and simple layout cues "
    "(left/right, foreground/background, walls, furniture, doors). "
    "No speculation beyond the image."
)


def openai_api_key() -> str | None:
    """Return ``OPENAI_API_KEY`` from the environment or a local ``.env``."""
    key = os.environ.get("OPENAI_API_KEY")
    if key:
        return key
    for base in (Path.cwd(), Path(__file__).resolve().parents[3]):
        env_path = base / ".env"
        if not env_path.is_file():
            continue
        for line in env_path.read_text(encoding="utf-8").splitlines():
            if line.startswith("OPENAI_API_KEY="):
                return line.split("=", 1)[1].strip().strip("'\"")
    return None


def caption_keyframe(
    frame_id: int,
    t: float,
    jpeg_b64: str,
    *,
    model: str = DEFAULT_CAPTION_MODEL,
    api_key: str | None = None,
) -> tuple[str, str]:
    """Caption one JPEG keyframe. Returns ``(frame_tag, caption_text)``."""
    key = api_key if api_key is not None else openai_api_key()
    if not key:
        raise RuntimeError("OPENAI_API_KEY missing")
    from dimos.agents.basic_harness import BasicAgentHarness

    tag = f"frame_{int(frame_id)}_t{float(t):.2f}"
    agent = BasicAgentHarness(
        model=model,
        api_key=key,
        agent_name="graph_frame_caption",
    )
    content = [
        {"type": "input_text", "text": CAPTION_PROMPT},
        {"type": "input_text", "text": f"Frame {tag} at t={t}s"},
        {"type": "input_image", "image_url": f"data:image/jpeg;base64,{jpeg_b64}"},
    ]
    text, _ = agent.complete([{"role": "user", "content": content}], case_id=tag)
    return tag, (text or "").strip()
