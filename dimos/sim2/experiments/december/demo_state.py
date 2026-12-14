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

"""State-path comparison. PR imports are isolated by interpreter. No simulator or robot commands."""

from __future__ import annotations

import gc
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from typing import Any

import mujoco as mj
import numpy as np

import dimos

ROOT = Path(os.environ["R"])
BRANCH = os.environ["SIDE"]
PIM = BRANCH == "p"
code = Path(os.environ["P" if PIM else "J"])
assert Path(dimos.__file__).resolve().is_relative_to(code)
if PIM:
    from dimos.sim2.module import SimModule, WorldState
    from dimos.sim2.physics.mujoco import MujocoBackend
else:
    from dimos.packages.sim2.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2.protocols.sim import WorldMirror, WorldObservations, WorldWriter

assert Path(inspect.getsourcefile(MujocoBackend)).resolve().is_relative_to(code)
ns = time.perf_counter_ns
clock = time.thread_time_ns


def checksum(p: str | Path) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


class BaseCase:
    def __init__(self, case: str) -> None:
        self.case = case
        self.kitchen = case == "kitchen"
        if self.kitchen:
            self.m = m = mj.MjModel.from_binary_path(str(ROOT / "kitchen.mjb"))
            layout = json.loads((ROOT / "kitchen.json").read_text())
            self.revision = layout["scene"]
            with np.load(ROOT / "trajectory.npz") as replay:
                assert str(replay["scene"]) == self.revision
                self.states = replay["states"]
                self.gains = replay["gains"]
            self.roots = layout["roots"]
            self.groups = layout["joints"]
            self.robot_ids = ("main", "main/left_hand", "main/right_hand")
        else:
            path = ROOT / "scenes" / f"{case}.xml"
            self.revision = checksum(path)
            self.m = m = mj.MjModel.from_xml_path(str(path))
            self.roots = {"robot0": m.body("robot0/base").id}
            # Synthetic fixture has one 29-DOF chain, four sensor frames and N free boxes.
            self.roots.update({f"prop{i}": m.body(f"prop{i}/box").id for i in range(int(case))})
            self.robot_ids = ("robot0",)
            assert m.nbody == int(case) + 35
        self.d = d = mj.MjData(m)
        self.ids = np.flatnonzero(
            (m.jnt_type == mj.mjtJoint.mjJNT_HINGE) | (m.jnt_type == mj.mjtJoint.mjJNT_SLIDE)
        )
        self.q = m.jnt_qposadr[self.ids]
        self.v = m.jnt_dofadr[self.ids]
        self.jnames = [m.joint(int(j)).name for j in self.ids]
        free = m.jnt_type == mj.mjtJoint.mjJNT_FREE
        self.freeq = m.jnt_qposadr[free]
        self.freev = m.jnt_dofadr[free]
        self.root_ids = np.array(list(self.roots.values()), dtype=int)
        self.nb = m.nbody - 1
        self.b = b = object.__new__(MujocoBackend)
        b.model, b.data = m, d
        if PIM:
            b.body_ids = tuple(m.body(i).name for i in range(1, m.nbody))
            b.joint_ids = tuple(self.jnames)
            self.sim = s = object.__new__(SimModule)
            s.config = SimpleNamespace(dt_ns=int(1e9 * m.opt.timestep), joint_ids=())
            s._backend = b
            s._model_revision = self.revision
            s._clock_id = "63d8da49ace7408b8e3fc3196a1097fe"
            s._epoch = 0
        else:
            b._robots = {k: SimpleNamespace(odom_frame=None) for k in self.robot_ids}
            b._roots = self.roots
            b._joints = {
                k: b._joints_of(k, idx) if k in self.robot_ids else ([], [])
                for k, idx in self.roots.items()
            }
            if self.kitchen:
                assert json.loads(json.dumps(b._joints)) == self.groups
            b._resend_tolerance = 1e-6
            b._refusals = []
            assert len(set(self.jnames)) == len(self.jnames)
            names = {f"{k}/{n}" for k, (_, ns) in b._joints.items() for n in ns}
            assert names == set(self.jnames), (names - set(self.jnames), set(self.jnames) - names)
        self.info = dict(
            nbody=self.nb, roots=len(self.roots), scalar=len(self.jnames), revision=self.revision
        )

    def start(self, kind: str) -> None:
        self.kind = kind
        if not PIM:
            self.b.world = WorldWriter()
            self.b._sent = {}
            self.b._sent_joints = {}
            self.b._announced = False
            self.mirror = WorldMirror()
            self.ridx = self.jidx = None

    def state(self, i: int, fraction: float | None) -> None:
        d, m = self.d, self.m
        if self.kitchen:
            mj.mj_setState(m, d, self.states[i], mj.mjtState.mjSTATE_INTEGRATION)
            m.actuator_gainprm[:, 0] = self.gains[i, :, 0]
            m.actuator_biasprm[:, :3] = self.gains[i, :, 1:]
        else:
            d.time = i * 0.02
            phase = 2 * math.pi * d.time
            d.qpos[self.q] = 0.02 * np.sin(phase + np.arange(len(self.q)) * 0.1)
            d.qvel[self.v] = 0.02 * 2 * math.pi * np.cos(phase + np.arange(len(self.v)) * 0.1)
            d.qpos[self.freeq] = m.qpos0[self.freeq]
            d.qvel[self.freev] = 0
            c = math.ceil(len(self.freeq) * fraction)
            if c:
                phases = phase + np.arange(c) * 0.017
                d.qpos[self.freeq[:c]] += 0.01 * np.sin(phases)
                d.qvel[self.freev[:c]] = 0.01 * 2 * math.pi * np.cos(phases)
        mj.mj_forward(m, d)
        if PIM:
            self.sim._time_ns = round(d.time * 1e9)
        elif self.kind == "jfull":
            # Prior study's ablation, excluding cache reset from timers.
            self.b._sent.clear()
            self.b._sent_joints.clear()

    def capture(self) -> Any:
        if PIM:
            return self.sim._inspect()
        return self.b.frame()

    def read(self, payload: bytes) -> tuple[np.ndarray, np.ndarray]:
        if PIM:
            state = WorldState.lcm_decode(payload)
            rows = state.bodies
            root = np.array([pim_row(rows[i - 1]) for i in self.root_ids])
            j = state.joint_truth
            joints = np.column_stack((j.position, j.velocity, j.effort))
        else:
            packet = WorldObservations.lcm_decode(payload)
            w = self.mirror
            w.apply(packet)
            if self.ridx is None:
                self.ridx = [w.ids[k] for k in self.roots]
                self.jidx = [w.ids[k] for k in self.jnames]
            with w.lock:
                entities = w.entities
                root = np.array(
                    [
                        np.concatenate(
                            (entities[i].pose, entities[i].velocity, entities[i].acceleration)
                        )
                        for i in self.ridx
                    ]
                )
                joints = np.array([entities[i].joint for i in self.jidx])
        return root, joints

    def reference(self) -> tuple[np.ndarray, np.ndarray]:
        m, d = self.m, self.d
        r = np.empty((len(self.roots), 19))
        r[:, :3] = d.xpos[self.root_ids]
        r[:, 3:7] = d.xquat[self.root_ids][:, [1, 2, 3, 0]]
        v, a = np.empty(6), np.empty(6)
        for k, b in enumerate(self.root_ids):
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_XBODY, int(b), v, 0)
            mj.mj_objectAcceleration(m, d, mj.mjtObj.mjOBJ_XBODY, int(b), a, 0)
            r[k, 7:10], r[k, 10:13] = v[3:], v[:3]
            r[k, 13:16], r[k, 16:19] = a[3:] + m.opt.gravity, a[:3]
        return r, np.column_stack((d.qpos[self.q], d.qvel[self.v], d.qfrc_actuator[self.v]))


def pim_row(b: Any) -> tuple[float, ...]:
    pos, rot = b.pose.position, b.pose.orientation
    v, w = b.twist.linear, b.twist.angular
    a, l = b.acceleration.linear, b.acceleration.angular
    return (
        pos.x,
        pos.y,
        pos.z,
        rot.x,
        rot.y,
        rot.z,
        rot.w,
        v.x,
        v.y,
        v.z,
        w.x,
        w.y,
        w.z,
        a.x,
        a.y,
        a.z,
        l.x,
        l.y,
        l.z,
    )


def one(
    c: BaseCase,
    kind: str,
    start: int,
    count: int,
    warm: int,
    fraction: float | None,
    repeat: int,
    stride: int = 1,
) -> dict[str, Any]:
    gc.collect()
    c.start(kind)
    rows = []
    diff = np.zeros(4)
    h = hashlib.sha256()
    for z in range(-warm, count):
        i = start + z * stride
        c.state(i, fraction)
        h.update(c.d.qpos.tobytes())
        h.update(c.d.qvel.tobytes())
        cpu = clock()
        t = ns()
        f = c.capture()
        t1 = ns()
        buf = f.lcm_encode()
        t2 = ns()
        root, joints = c.read(buf)
        t3 = ns()
        end = clock()
        if z == -warm:
            initial = len(buf)
        if z >= 0:
            rows.append(
                [
                    t1 - t,
                    t2 - t1,
                    t3 - t2,
                    t3 - t,
                    end - cpu,
                    len(buf),
                    (c.nb if kind == "packed" else len(f.bodies)) if PIM else f.body_states_length,
                    len(joints) if PIM else f.joint_states_length,
                ]
            )
        # Include acceleration: pose and velocity alone govern Jeff's suppression.
        if c.kitchen or z in (-1, 0, count // 2, count - 1):
            ar, br = c.reference()
            err = abs(ar - root)
            e = np.array(
                [
                    np.max(err[:, :7]),
                    np.max(err[:, 7:13]),
                    np.max(err[:, 13:]),
                    np.max(abs(joints - br)),
                ]
            )
            if not np.isfinite(e).all():
                raise ValueError((c.case, z, e))
            diff = np.maximum(diff, e)
        if z == 0 and kind != "jdelta":
            assert np.max(diff) < 1.0e-10, diff
        del f, buf, root, joints
    return dict(
        case=c.case,
        kind=kind,
        repeat=repeat,
        start=start,
        count=count,
        stride=stride,
        warm=warm,
        fraction=fraction,
        info=c.info,
        initial=initial,
        rows=rows,
        max_error=diff.tolist(),
        hash=h.hexdigest(),
    )


if __name__ == "__main__":
    from demo_probe import Case

    print(
        json.dumps(
            dict(
                ready=True,
                side=BRANCH,
                code=str(code),
                python=sys.version,
                mu=mj.__version__,
                numpy=np.__version__,
                source=inspect.getsourcefile(MujocoBackend),
                src_sha=checksum(inspect.getsourcefile(MujocoBackend)),
            )
        ),
        flush=True,
    )
    c = None
    for line in sys.stdin:
        x = json.loads(line)
        scenario = x.pop("case")
        if c is None or c.case != scenario:
            c = Case(scenario)
        result = one(c, **x)
        print(json.dumps(result), flush=True)
