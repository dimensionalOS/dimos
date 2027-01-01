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

"""Checks of the local relay and the cockpit page. Run it inside the VM.

cockpit.py page                    the page, its files and the two API calls answer
cockpit.py flow [--wait S] [--channels C ...]
                                   a viewer is connected and the channels carry frames
cockpit.py mark                    remember the robot position and the teleop counter
cockpit.py moved --min-m M         the robot moved at least M metres since the mark
cockpit.py moved --max-m M         the robot moved at most M metres since the mark

Each command prints what it measured, then PASS or FAIL. The exit code is 0 on PASS.
"""

import argparse
import json
import math
from pathlib import Path
import re
import sys
import time
from typing import Any

import requests

from dimos.porcelain.dimos import Dimos

BASE = "http://127.0.0.1:7780"
CHANNELS = ("color_image", "odom", "global_costmap", "global_map")
MARK = Path.home() / ".cache" / "ait_cockpit_mark.json"


def stats() -> dict[str, Any]:
    reply: dict[str, Any] = requests.get(f"{BASE}/api/stats", timeout=10).json()
    return reply


def page() -> bool:
    ok = True
    index = requests.get(f"{BASE}/", timeout=10)
    print(f"index status={index.status_code} title={'<title>dimOS Cockpit</title>' in index.text}")
    ok &= index.status_code == 200 and "<title>dimOS Cockpit</title>" in index.text
    files = re.findall(r'(?:src|href)="(/[^"]+)"', index.text)
    ok &= any(f.endswith(".js") for f in files) and any(f.endswith(".css") for f in files)
    for path in [*files, "/sdk.js"]:
        reply = requests.get(BASE + path, timeout=10)
        print(f"{path} status={reply.status_code} bytes={len(reply.content)}")
        ok &= reply.status_code == 200 and len(reply.content) > 1000
    info = requests.get(f"{BASE}/api/info", timeout=10).json()
    print(f"info {json.dumps(info)}")
    ok &= str(info.get("wtUrl", "")).startswith("https://127.0.0.1:")
    ok &= bool(info.get("certHash")) and isinstance(info.get("v"), int)
    robots = stats()["robots"]
    print(f"robots {json.dumps(robots)}")
    ok &= len(robots) == 1 and robots[0]["model"] == "unitree_go2"
    return ok


def frames_sent(channels: list[str]) -> tuple[int, dict[str, int]] | None:
    """Sent frame counters for a subscribed viewer, or None if there is none."""
    reply = stats()
    for viewer in reply["perViewer"]:
        if viewer["watched"] in reply["perRobot"] and set(channels) <= set(viewer["subs"]):
            return viewer["id"], {
                ch: viewer["channels"].get(ch, {}).get("sent", 0) for ch in channels
            }
    return None


def flow(wait_s: float, channels: list[str]) -> bool:
    deadline = time.monotonic() + wait_s
    first = frames_sent(channels)
    while first is None and time.monotonic() < deadline:
        time.sleep(2)
        first = frames_sent(channels)
    if first is None:
        print(f"no viewer subscribed to {', '.join(channels)} within {wait_s:.0f} s")
        return False
    time.sleep(20)
    second = frames_sent(channels)
    if second is None or second[0] != first[0]:
        print("the viewer left during the measurement")
        return False
    gained = {ch: second[1][ch] - first[1][ch] for ch in channels}
    print("frames sent in 20 s: " + " ".join(f"{ch}=+{n}" for ch, n in gained.items()))
    return all(n > 0 for n in gained.values())


def measure() -> dict[str, float]:
    odom = Dimos.connect().peek_stream("odom", timeout=10.0)
    return {
        "x": odom.position.x,
        "y": odom.position.y,
        "teleop_forwarded": stats()["teleopForwarded"],
    }


def moved(min_m: float | None, max_m: float | None) -> bool:
    before = json.loads(MARK.read_text())
    now = measure()
    distance = math.hypot(now["x"] - before["x"], now["y"] - before["y"])
    forwarded = now["teleop_forwarded"] - before["teleop_forwarded"]
    print(f"moved_m={distance:.2f} teleop_forwarded=+{forwarded:.0f}")
    if min_m is not None:
        return distance >= min_m and forwarded > 0
    return max_m is not None and distance <= max_m


def main() -> None:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("page")
    flow_parser = sub.add_parser("flow")
    flow_parser.add_argument("--wait", type=float, default=120.0)
    flow_parser.add_argument("--channels", nargs="+", default=list(CHANNELS))
    sub.add_parser("mark")
    moved_parser = sub.add_parser("moved")
    moved_parser.add_argument("--min-m", type=float)
    moved_parser.add_argument("--max-m", type=float)
    args = parser.parse_args()

    if args.command == "page":
        ok = page()
    elif args.command == "flow":
        ok = flow(args.wait, args.channels)
    elif args.command == "mark":
        MARK.parent.mkdir(parents=True, exist_ok=True)
        MARK.write_text(json.dumps(measure()))
        ok = True
    else:
        ok = moved(args.min_m, args.max_m)
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
