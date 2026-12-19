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

"""Train an optional SuperMimic response model and actor on privileged wrist trials."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from privileged import fit
import torch
from torch import Tensor


def transition(state: Tensor, act: Tensor, pred: Tensor) -> Tensor:
    # Preserve the measured clock and command recurrence throughout imagination.
    carry = (1 - 0.13) ** 5
    return torch.cat(
        [pred[:, :-3], state[:, -3:-2] + 0.05, carry * state[:, -2:] + (1 - carry) * act], dim=1
    )


def reward(s: Tensor, a: Tensor) -> Tensor:
    error = s[:, :2].square().sum(1)
    tilt = s[:, 4:6].square().sum(1)
    displacement = s[:, 6:8].square().sum(1)
    slew = (a - s[:, -2:]).square().sum(1)
    return -(error + 0.3 * tilt + 0.25 * displacement + 0.15 * slew + 0.008 * a.square().sum(1))


def inputs(group: str, dirs: list[Path]) -> tuple[NDArray[Any], NDArray[Any]]:
    states = []
    actions = []
    for folder in dirs:
        for path in sorted(folder.glob(group + "*.npz")):
            with np.load(path) as row:
                states.append(row["states"])
                actions.append(row["actions"])
    return np.stack(states), np.stack(actions)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "data", type=Path, nargs="+", help="Initial collection followed by any on-policy rounds"
    )
    args = parser.parse_args()
    torch.set_num_threads(1)
    s, a = inputs("train", args.data)
    v, u = inputs("valid", args.data[:1])
    result = fit(
        s,
        a,
        reward,
        valid_states=v,
        valid_actions=u,
        transition=transition,
        model_steps=950,
        actor_steps=450,
        horizon=8,
    )
    result.save(args.out)


if __name__ == "__main__":
    main()
