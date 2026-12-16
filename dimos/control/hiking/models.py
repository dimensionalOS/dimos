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

"""Install or check the pinned Hiking models explicitly, outside the robot runtime."""

import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import requests

from dimos.control.hiking.policy import (
    CHECKPOINT_HASHES,
    CHECKPOINT_REVISION,
    model_directory,
    verified_checkpoint,
)

_MIRROR = (
    f"https://raw.githubusercontent.com/Haydenil/Hiking_deploy/{CHECKPOINT_REVISION}/"
    "hiking-in-the-wild_Data%26Model/data%26model/checkpoints"
)
_MAX_BYTES = 4 * 1024 * 1024  # Largest pinned file is under 3 MiB.


def _download(directory: Path, name: str, expected: str) -> None:
    target = directory / name
    target.parent.mkdir(parents=True, exist_ok=True)
    # Stage on the destination filesystem. Only replace after the entire file verifies.
    with TemporaryDirectory(dir=target.parent) as staging:
        candidate = Path(staging) / target.name
        with requests.get(
            f"{_MIRROR}/{name}", stream=True, timeout=30, allow_redirects=False
        ) as response:
            if response.status_code != 200:
                raise OSError(f"HTTP {response.status_code} downloading {name}")
            with candidate.open("xb") as file:
                for chunk in response.iter_content(chunk_size=65536):
                    if file.tell() + len(chunk) > _MAX_BYTES:
                        raise ValueError(f"Oversized response for {name}")
                    file.write(chunk)
        verified_checkpoint(candidate, expected)
        candidate.replace(target)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Only verify existing files offline")
    parser.add_argument(
        "--directory",
        type=Path,
        default=model_directory(),
        help="Checkpoints directory (default: %(default)s)",
    )
    args = parser.parse_args(argv)
    directory = args.directory.expanduser()
    try:
        for name, digest in CHECKPOINT_HASHES.items():
            try:
                verified_checkpoint(directory / name, digest)
            except (FileNotFoundError, ValueError):
                if args.check:
                    raise
                print(f"Downloading {name}", flush=True)
                _download(directory, name, digest)
    except (OSError, ValueError) as error:
        print(f"Hiking checkpoint error: {error}", file=sys.stderr)
        return 1
    print(f"Verified {len(CHECKPOINT_HASHES)} Hiking files in {directory}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
