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

"""Keyframe captions for the live graph path."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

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
    seen: set[Path] = set()
    for base in (Path.cwd(), *Path(__file__).resolve().parents):
        if base in seen:
            continue
        seen.add(base)
        env_path = base / ".env"
        if not env_path.is_file():
            continue
        try:
            lines = env_path.read_text(encoding="utf-8").splitlines()
        except (OSError, UnicodeDecodeError):
            continue
        for line in lines:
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
    timeout: float | None = None,
    max_retries: int | None = None,
) -> tuple[str, str]:
    """Caption one JPEG keyframe. Returns ``(frame_tag, caption_text)``."""
    key = api_key if api_key is not None else openai_api_key()
    if not key:
        raise RuntimeError("OPENAI_API_KEY missing")
    from openai import OpenAI

    tag = f"frame_{int(frame_id)}_t{float(t):.2f}"
    client_kwargs: dict[str, Any] = {"api_key": key}
    if timeout is not None:
        client_kwargs["timeout"] = timeout
        client_kwargs["max_retries"] = 0 if max_retries is None else max_retries
    elif max_retries is not None:
        client_kwargs["max_retries"] = max_retries
    client = OpenAI(**client_kwargs)
    content: list[dict[str, str]] = [
        {"type": "input_text", "text": CAPTION_PROMPT},
        {"type": "input_text", "text": f"Frame {tag} at t={t}s"},
        {"type": "input_image", "image_url": f"data:image/jpeg;base64,{jpeg_b64}"},
    ]
    payload: Any = [{"role": "user", "content": content}]
    response = client.responses.create(model=model, input=payload)
    text = getattr(response, "output_text", None) or ""
    return tag, str(text).strip()
