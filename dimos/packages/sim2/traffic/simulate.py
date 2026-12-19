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

"""Run a scene's traffic with no simulator and draw it top-down: ``python -m dimos.packages.sim2.traffic.simulate scene.usda out.png [--seconds 120] [--near x y r]``; prints how close any two agents came."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from dimos.packages.sim2.traffic.agents import Traffic
from dimos.packages.sim2.traffic.map import TrafficMap
from dimos.packages.sim2.traffic.plot import plot_map


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seconds", type=float, default=120.0)
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--near",
        type=float,
        nargs=3,
        metavar=("X", "Y", "R"),
        help="only agents within R m of (X, Y), and draw only there",
    )
    args = parser.parse_args()
    tmap = TrafficMap.from_usd(args.scene)
    center = tuple(args.near[:2]) if args.near else None
    traffic = Traffic(tmap, seed=args.seed, center=center, near=args.near[2] if args.near else None)
    trails = {a.name: [] for a in traffic.agents}
    closest = np.inf
    modes: dict[str, int] = {}
    for _ in range(int(args.seconds / args.dt)):
        traffic.step(args.dt)
        for a in traffic.agents:
            trails[a.name].append(a.xy.copy())
            modes[a.mode] = modes.get(a.mode, 0) + 1
        people = np.array([a.xy for a in traffic.agents if a.kind == "pedestrian"])
        if len(people) > 1:
            d = np.linalg.norm(people[:, None] - people[None], axis=2) + np.eye(len(people)) * 1e9
            closest = min(closest, float(d.min()))
    kinds = {
        a.name: (
            "car"
            if a.kind == "car"
            else "group"
            if a.group >= 0
            else "jogger"
            if a.mode == "jog"
            else "pedestrian"
        )
        for a in traffic.agents
    }
    region = (
        (
            args.near[0] - args.near[2],
            args.near[1] - args.near[2],
            args.near[0] + args.near[2],
            args.near[1] + args.near[2],
        )
        if args.near
        else None
    )
    plot_map(
        tmap,
        args.out,
        trails={n: (kinds[n], np.array(t)) for n, t in trails.items()},
        region=region,
        title=f"{len(traffic.agents)} agents, {args.seconds:.0f} s: people (pink, groups purple, joggers red), cars (green)",
    )
    parked = sum(
        1
        for a in traffic.agents
        if a.kind == "car" and a.mode in ("parked", "reverse_in", "pull_out")
    )
    print(
        f"{sum(a.kind == 'pedestrian' for a in traffic.agents)} people, {sum(a.kind == 'car' for a in traffic.agents)} cars; "
        f"closest two people {closest:.2f} m; agent-steps per mode {modes}; cars parking/parked now {parked}"
    )


if __name__ == "__main__":
    main()
