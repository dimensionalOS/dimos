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

"""Ask the running stack's policy for chunks from the live robot, and send none of them.

It only reaches the policy through ``RolloutPreviewSpec``, which has no way to
start a rollout. Each preview is printed and all are saved as JSON.

    python -m dimos.imitation.policy.lerobot.demo_preview_rollout --count 3 --out previews.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import numpy as np

from dimos.imitation.policy.lerobot.module import RolloutPreviewSpec
from dimos.porcelain.dimos import Dimos


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--interval", type=float, default=2.0, help="seconds between previews")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    driver = Dimos.connect()
    try:
        policy = driver.find_module_by_spec(RolloutPreviewSpec)
        status = policy.preflight_rollout()
        print("preflight:", {k: v for k, v in status.items() if k != "policy_path"}, flush=True)
        if status["last_error"] or not status["policy_ready"]:
            return
        previews = []
        for index in range(args.count):
            if index:
                time.sleep(args.interval)
            preview = policy.preview_rollout()
            previews.append(preview)
            actions = np.asarray(preview["actions"])
            state = np.asarray(preview["state"])
            print(
                f"preview {index}: {len(actions)} steps, inference {preview['inference_s']:.2f} s, "
                f"guard: {preview['guard_problem'] or 'OK'}, clipped: {preview['clipped_joints']}\n"
                f"  state        {np.round(state, 3).tolist()}\n"
                f"  first action {np.round(actions[0], 3).tolist()}\n"
                f"  last action  {np.round(actions[-1], 3).tolist()}",
                flush=True,
            )
        args.out.write_text(json.dumps(previews, indent=1))
        print(f"saved {args.out}")
    finally:
        driver.stop()


if __name__ == "__main__":
    main()
