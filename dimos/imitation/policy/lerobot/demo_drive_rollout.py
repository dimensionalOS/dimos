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

"""Preflight, run for a while, and stop the policy of the running stack, printing status.

The scripted form of the rollout buttons in ``dimos imitation control``; made
for simulated runs. On a real robot, keep a hand on the stop button.

    python -m dimos.imitation.policy.lerobot.demo_drive_rollout --seconds 30
    python -m dimos.imitation.policy.lerobot.demo_drive_rollout --chunks 1
    python -m dimos.imitation.policy.lerobot.demo_drive_rollout --preflight-only
"""

from __future__ import annotations

import argparse
import time

from dimos.imitation.policy.lerobot.module import RolloutControlSpec
from dimos.porcelain.dimos import Dimos


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--seconds", type=float, default=30.0, help="stop after this long")
    parser.add_argument(
        "--chunks", type=int, default=None, help="stop after this many chunks have run"
    )
    parser.add_argument("--preflight-only", action="store_true")
    args = parser.parse_args()

    driver = Dimos.connect()
    try:
        policy = driver.find_module_by_spec(RolloutControlSpec)
        status = policy.preflight_rollout()
        print("preflight:", status, flush=True)
        if args.preflight_only or status["last_error"] or not status["policy_ready"]:
            return
        print("start:", policy.start_rollout(max_chunks=args.chunks), flush=True)
        end = time.monotonic() + args.seconds
        try:
            while time.monotonic() < end:
                time.sleep(0.5 if args.chunks else 2.0)
                status = policy.rollout_status()
                print("status:", status, flush=True)
                if not status["active"]:
                    break
        finally:
            print("stop:", policy.stop_rollout(), flush=True)
    finally:
        driver.stop()


if __name__ == "__main__":
    main()
