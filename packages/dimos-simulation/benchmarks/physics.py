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

"""Compare Python and native MuJoCo on the same unpaced SimModule command stream."""

import argparse
from collections.abc import Iterator
from contextlib import contextmanager
from importlib.metadata import version
from multiprocessing import get_context
from pathlib import Path
from statistics import median
from time import perf_counter_ns

from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.physics.native import NativeMujocoBackend
from dimos.sim2.state import entity_id, source_id, timestamp, wall_time_ns
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

DT = 2_000_000
EPOCH = 1_700_000_000_000_000_000
SOURCE = source_id("benchmark")
BACKENDS = {"python": MujocoBackend, "native": NativeMujocoBackend}


def replicate(usd: str, copies: int) -> str:
    """Extend the checked-in fixture with independent, spaced two-axis arms."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "pushers", None)
    stage = pxr.Usd.Stage.Open(layer)
    src = "/world/world/left_mount"
    for i in range(1, copies + 1):
        dst = f"/world/world/pusher{i}"
        pxr.Sdf.CopySpec(layer, src, layer, dst)
        shift = (0, -1.25 * i, 0)
        xform = pxr.Gf.Matrix4d(1).SetTranslate(pxr.Gf.Vec3d(*shift))
        stage.GetPrimAtPath(dst).GetAttribute("xformOp:transform").Set(xform)
        anchor = stage.GetPrimAtPath(dst + "/left_mount_joint")
        anchor.GetAttribute("physics:localPos0").Set(pxr.Gf.Vec3f(*shift))
        for axis in ("x", "y"):
            actuator = (
                "/world/actuator__world_world_left_mount_cartesian_pusher_joints_slide_" + axis
            )
            clone = actuator.replace("left_mount", f"pusher{i}")
            pxr.Sdf.CopySpec(layer, actuator, layer, clone)
            stage.GetPrimAtPath(clone).GetRelationship("mjc:target").SetTargets(
                [dst + "/cartesian_pusher/joints/slide_" + axis]
            )
    return str(layer.ExportToString())


@contextmanager
def loaded(name: str, world: UsdModel) -> Iterator[tuple[SimModule, float]]:
    start = perf_counter_ns()
    sim = SimModule(scene=world, backend=BACKENDS[name], dt_ns=DT, pace_to_wall_time=False)
    try:
        sim._scene = world
        sim._load()
        elapsed_ms = (perf_counter_ns() - start) / 1e6
        sim._time_ns = EPOCH  # Same epoch for byte-for-byte WorldState comparisons.
        yield sim, elapsed_ms
    finally:
        sim._backend.close()
        sim.stop()


def commands(sim: SimModule) -> list[list[JointCommand]]:
    return [
        [
            JointCommand(
                joint_id=entity_id(j),
                position=x if j.endswith("slide_x") else 0.0,
                velocity=0.0,
                effort=0.0,
                kp=200.0,
                kd=20.0,
            )
            for j in sim._backend.driven_joint_ids
        ]
        for x in (0.65, 0.04)
    ]


def tick(sim: SimModule, rows: list[JointCommand]) -> WorldState:
    now = sim._time_ns
    sim.submit(
        SimActions(
            timestamp=timestamp(now),
            source_id=SOURCE,
            apply_at_ns=now,
            duration_ns=DT,
            joint_commands_length=len(rows),
            joint_commands=rows,
        )
    )
    sim._apply_commands()
    sim._sample_truth()
    sample = sim._observations.get_nowait()
    sim._step()
    return sample


def check(sim: SimModule, steps: int) -> None:
    status = sim.status()
    assert status["accepted_commands"] == steps and status["time_ns"] == EPOCH + steps * DT, status
    for key in ("late_commands", "rejected_commands", "expired_targets", "dropped_observations"):
        assert status[key] == 0, status


def verify(world: UsdModel, steps: int, arms: int) -> None:
    with loaded("python", world) as (a, _), loaded("native", world) as (b, _):
        ids = ("body_ids", "joint_ids", "driven_joint_ids", "root_ids")
        for field in ids:
            assert getattr(a._backend, field) == getattr(b._backend, field), field
        rows = commands(a)
        assert len(rows[0]) == arms * 2
        for i in range(steps):
            batch = rows[i // 200 % 2]
            left, right = tick(a, batch), tick(b, batch)
            assert wall_time_ns(left) == EPOCH + i * DT
            assert left.lcm_encode() == right.lcm_encode(), f"WorldState mismatch at tick {i}"
        check(a, steps)
        check(b, steps)
        assert a._inspect().lcm_encode() == b._inspect().lcm_encode()
        print(f"{arms} pushers, {steps + 1} byte-identical WorldState messages", flush=True)


def trial(name: str, world: UsdModel, steps: int) -> dict[str, float]:
    # Fresh process per trial. Interpreter/import time and fixture I/O are excluded.
    with loaded(name, world) as (sim, first_ms):
        warmup = commands(sim)[0]
        for _ in range(10):
            tick(sim, warmup)
    with loaded(name, world) as (sim, warm_ms):
        rows = commands(sim)
        backend = sim._backend
        backend.apply_action(rows[0], [])
        start = perf_counter_ns()
        for _ in range(steps):
            backend.step()
        step_us = (perf_counter_ns() - start) / (steps * 1e3)
        sim._inspect()
        start = perf_counter_ns()
        for _ in range(steps):
            sim._inspect()
        capture_us = (perf_counter_ns() - start) / (steps * 1e3)
        backend.reset()
        start = perf_counter_ns()
        for i in range(steps):
            backend.apply_action(rows[i // 200 % 2], [])
            backend.step()
        command_step_us = (perf_counter_ns() - start) / (steps * 1e3)
        backend.reset()
        start = perf_counter_ns()
        for i in range(steps):
            tick(sim, rows[i // 200 % 2])
        tick_us = (perf_counter_ns() - start) / (steps * 1e3)
        check(sim, steps)
    return dict(
        first_load_ms=first_ms,
        warm_load_ms=warm_ms,
        step_us=step_us,
        capture_us=capture_us,
        command_step_us=command_step_us,
        scheduled_tick_us=tick_us,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=6)
    parser.add_argument("--steps", type=int, default=2000)
    args = parser.parse_args()
    fixture = Path(__file__).resolve().parents[1] / "python/dimos/sim2/fixtures/pushers.usda"
    usd = fixture.read_text()
    print(f"MuJoCo {version('mujoco')}, {args.rounds} paired trials of {args.steps} steps")
    for copies in (0, 6):
        world = UsdModel.from_layer(replicate(usd, copies) if copies else usd)
        verify(world, args.steps, 2 + copies)
        results: dict[str, list[dict[str, float]]] = {name: [] for name in BACKENDS}
        # Alternate order and give each trial a fresh process for the first-load measurement.
        with get_context("spawn").Pool(1, maxtasksperchild=1) as pool:
            for i in range(args.rounds):
                for name in reversed(BACKENDS) if i % 2 else BACKENDS:
                    results[name].append(pool.apply(trial, (name, world, args.steps)))
        print(f"{'Median':<21} {'Python':>10} {'Native':>10} {'Ratio':>9}")
        for phase in results["python"][0]:
            python = median(row[phase] for row in results["python"])
            native = median(row[phase] for row in results["native"])
            print(f"{phase:<21} {python:10.2f} {native:10.2f} {python / native:8.2f}x")


if __name__ == "__main__":
    main()
