# Copyright 2025-2026 Dimensional Inc.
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

"""Check the AppImage archive list against the code."""

import argparse
import csv
from pathlib import Path
import re
import sys

MANIFEST = Path(__file__).with_name("data.tsv")
ROOT = MANIFEST.resolve().parents[2]
# The folders whose files are imported as dimos.*, as in packages/app/python/dimos/codebase_checks/sources.py.
CODE = sorted(ROOT.glob("packages/*/python/dimos"))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--build-inputs",
        action="store_true",
        help="print the SHA-256 of each reviewed archive for packaging",
    )
    args = parser.parse_args()
    code = "".join(
        path.read_text(encoding="utf-8") for folder in CODE for path in folder.rglob("*.py")
    )
    archives: dict[str, str] = {}
    with MANIFEST.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream, delimiter="\t"):
            if not all(
                row.get(key)
                for key in (
                    "archive",
                    "sha256",
                    "owner_area",
                    "licence",
                    "reviewed_by",
                    "use_and_evidence",
                )
            ):
                raise ValueError(f"Missing manifest field at row {len(archives) + 2}")
            name, sha256 = row["archive"], row["sha256"]
            if not re.fullmatch(r"[\w.-]+", name) or name in archives:
                raise ValueError(f"Invalid or duplicate archive name: {name!r}")
            if not re.fullmatch(r"[0-9a-f]{64}", sha256):
                raise ValueError(f"Invalid SHA-256 for {name}: {sha256!r}")
            # The image holds this version of the archive, so the code has to ask for it.
            # The first 32 digits are the hash in a reference, as in "<hash>/<name>".
            if sha256[:32] not in code:
                raise ValueError(f"No Python file of dimos names {sha256[:32]}/{name}")
            if args.build_inputs and (
                row["reviewed_by"] == "pending" or "NOASSERTION" in row["licence"]
            ):
                raise ValueError(f"Owner or licence review pending for {name}")
            archives[name] = sha256
    if not archives:
        raise ValueError(f"No archives in {MANIFEST}")
    if args.build_inputs:
        print(*archives.values(), sep="\n")
    print(f"{len(archives)} archives", file=sys.stderr if args.build_inputs else sys.stdout)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
