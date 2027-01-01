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

"""Checks of the Rerun web viewer and of saved recordings. Run it inside the VM.

rerun_check.py web [--port P]            the web viewer page and its script and wasm files answer
rerun_check.py entities FILE [PATH ...]  the .rrd file can be read and holds the entity paths

Each command prints what it found, then PASS or FAIL. The exit code is 0 on PASS.
"""

import argparse
import re
import sys

import requests
from rerun.experimental import RrdReader


def web(port: int) -> bool:
    base = f"http://127.0.0.1:{port}/"
    try:
        page = requests.get(base, timeout=10)
    except requests.ConnectionError:
        print(f"no answer on port {port}")
        return False
    is_viewer = "Rerun SDK-bundled web viewer" in page.text
    print(f"page status={page.status_code} viewer={is_viewer}")
    names = sorted(set(re.findall(r"""["'](?:\./)?([\w./-]+\.(?:js|wasm))["']""", page.text)))
    ok = page.status_code == 200 and is_viewer
    ok &= any(n.endswith(".js") for n in names) and any(n.endswith(".wasm") for n in names)
    for name in names:
        reply = requests.get(base + name, timeout=30)
        print(f"{name} status={reply.status_code} bytes={len(reply.content)}")
        ok &= reply.status_code == 200 and len(reply.content) > 100000
    return ok


def entities(path: str, required: list[str]) -> bool:
    # stream() also reads a file that has no footer, which is what `rerun --save` writes.
    paths = sorted(str(p) for p in RrdReader(path).stream().collect().schema().entity_paths())
    print(f"entities {len(paths)}")
    print("\n".join(paths))
    missing = [p for p in required if p not in paths]
    if missing:
        print("missing " + " ".join(missing))
    return bool(paths) and not missing


def main() -> None:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("web").add_argument("--port", type=int, default=9878)
    entities_parser = sub.add_parser("entities")
    entities_parser.add_argument("file")
    entities_parser.add_argument("required", nargs="*")
    args = parser.parse_args()

    ok = web(args.port) if args.command == "web" else entities(args.file, args.required)
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
