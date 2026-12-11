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

"""Install pinned, hash-checked Humanoid-GPT policies without training dependencies."""

import argparse
import hashlib
import json
from pathlib import Path

import requests

from dimos.constants import CACHE_DIR

MANIFEST = Path(__file__).with_name("assets.json")
MODEL_DIR = CACHE_DIR / "humanoid_gpt"
TRACK_MODELS = {
    "transformer": "storage/ckpts/pns_wo_priv216_trans.onnx",
    "mlp": "storage/ckpts/pns_wo_priv264.onnx",
}
WALK_MODEL = "storage/ckpts/G1-Walk/07140632_G1-Walk_v2.0.0_baseline.onnx"


def verify(path: Path, expected: str) -> None:
    with path.open("rb") as stream:
        hasher = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            hasher.update(block)
        digest = hasher.hexdigest()
    if digest != expected:
        raise ValueError(f"Humanoid-GPT asset checksum mismatch: {path}")


def setup_models(destination: Path = MODEL_DIR, *, check: bool = False) -> None:
    manifest = json.loads(MANIFEST.read_text())
    for name, digest in manifest["files"].items():
        path = destination / name
        try:
            verify(path, digest)
            continue
        except (FileNotFoundError, ValueError):
            if check:
                raise
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + ".download")
        url = f"https://raw.githubusercontent.com/{manifest['repository']}/{manifest['revision']}/{name}"
        try:
            with requests.get(url, stream=True, timeout=(10, 120)) as response:
                response.raise_for_status()
                with temporary.open("wb") as stream:
                    for block in response.iter_content(chunk_size=1024 * 1024):
                        stream.write(block)
            verify(temporary, digest)
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--destination", type=Path, default=MODEL_DIR)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    setup_models(args.destination, check=args.check)
    print(f"Verified Humanoid-GPT assets in {args.destination}")


if __name__ == "__main__":
    main()
