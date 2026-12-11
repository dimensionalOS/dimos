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

"""Explicitly download and verify the released Holosoma tracker checkpoints."""

import argparse
from collections.abc import Sequence
import hashlib
import json
from pathlib import Path
import tempfile
from typing import Literal

import requests

from dimos.constants import CACHE_DIR

Variant = Literal["local", "global_mocap", "global_superodom"]
VARIANTS: tuple[Variant, ...] = ("local", "global_mocap", "global_superodom")
MANIFEST = Path(__file__).with_name("assets.json")
MODEL_DIR = CACHE_DIR / "holosoma"


def model_path(variant: Variant, directory: Path = MODEL_DIR) -> Path:
    manifest = json.loads(MANIFEST.read_text())
    return directory / str(manifest["models"][variant]["file"])


def verify(path: Path, expected: str) -> None:
    hasher = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            hasher.update(block)
    if hasher.hexdigest() != expected:
        raise ValueError(f"Holosoma checkpoint checksum mismatch: {path}")


def setup_models(
    directory: Path = MODEL_DIR, *, variants: Sequence[Variant] = VARIANTS, check: bool = False
) -> None:
    """Install selected checkpoints atomically; check mode never writes or downloads."""
    manifest = json.loads(MANIFEST.read_text())
    for variant in variants:
        asset = manifest["models"][variant]
        path = directory / asset["file"]
        try:
            verify(path, asset["sha256"])
            continue
        except (FileNotFoundError, ValueError):
            if check:
                raise
        url = (
            f"https://github.com/{manifest['repository']}/releases/download/"
            f"{manifest['release']}/{asset['file']}"
        )
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=directory, suffix=".download", delete=False) as stream:
            temporary = Path(stream.name)
            try:
                with requests.get(url, stream=True, timeout=(10, 120)) as response:
                    response.raise_for_status()
                    for block in response.iter_content(chunk_size=1024 * 1024):
                        stream.write(block)
                stream.close()
                verify(temporary, asset["sha256"])
                temporary.replace(path)
            finally:
                temporary.unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--destination", type=Path, default=MODEL_DIR)
    parser.add_argument("--variant", choices=VARIANTS, action="append")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    setup_models(args.destination, variants=args.variant or VARIANTS, check=args.check)
    print(f"Verified Holosoma assets in {args.destination}")


if __name__ == "__main__":
    main()
