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

"""Two bench controls. Neither is an implementation in a PR."""

from __future__ import annotations

from typing import Any

from demo_state import PIM, BaseCase as Base
from grid.common_msgs.SampleHeader import SampleHeader
from grid.sim_msgs.ArrayProbe import ArrayProbe
import mujoco as mj
import numpy as np


class Case(Base):
    def start(self, kind: str) -> None:
        super().start(kind)
        if not PIM:
            self.b._roots = dict(self.roots)
            self.b._joints = {k: v for k, v in self.b._joints.items() if k in self.roots}
        if kind == "jall":
            extra = set(range(1, self.m.nbody)) - set(self.roots.values())
            for i in sorted(extra):
                name = f"body_{i}"
                self.b._roots[name] = i
                self.b._joints[name] = ([], [])
        if kind == "packed":
            self.body = np.empty((self.nb, 19), dtype=np.float64)
            self.joint = np.empty((len(self.ids), 3), dtype=np.float64)
            self.pv = np.empty(6)
            self.pa = np.empty(6)
            self.offset = self.root_ids - 1

    def state(self, i: int, fraction: float | None) -> None:
        super().state(i, fraction)
        if self.kind == "jall":
            self.b._sent.clear()
            self.b._sent_joints.clear()

    def capture(self) -> Any:
        if self.kind != "packed":
            return super().capture()
        s, m, d = self.sim, self.m, self.d
        mj.mj_rnePostConstraint(m, d)
        x = self.body
        x[:, :3] = d.xpos[1:]
        x[:, 3:6] = d.xquat[1:, 1:]
        x[:, 6] = d.xquat[1:, 0]
        v, a = self.pv, self.pa
        for n in range(1, m.nbody):
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_XBODY, n, v, 0)
            mj.mj_objectAcceleration(m, d, mj.mjtObj.mjOBJ_XBODY, n, a, 0)
            x[n - 1, 7:10], x[n - 1, 10:13] = v[3:], v[:3]
            x[n - 1, 13:16], x[n - 1, 16:19] = a[3:], a[:3]
        x[:, 13:16] += m.opt.gravity
        self.joint[:, 0] = d.qpos[self.q]
        self.joint[:, 1] = d.qvel[self.v]
        self.joint[:, 2] = d.qfrc_actuator[self.v]
        h = SampleHeader(
            clock_id=s._clock_id,
            epoch=s._epoch,
            time_ns=s._time_ns,
            source_id="sim/observations",
            sequence=s._time_ns // s.config.dt_ns,
            frame_id="world",
        )
        return ArrayProbe(
            header=h,
            model_revision=s._model_revision,
            body_values_length=x.size,
            body_values=x.reshape(-1).tolist(),
            joint_values_length=self.joint.size,
            joint_values=self.joint.reshape(-1).tolist(),
            cbor_observations_length=0,
            cbor_observations=[],
        )

    def read(self, payload: bytes) -> tuple[np.ndarray, np.ndarray]:
        if self.kind != "packed":
            return super().read(payload)
        s = ArrayProbe.lcm_decode(payload)
        if s.model_revision != self.revision:
            raise ValueError("unknown model")
        data = np.asarray(s.body_values, dtype=float).reshape(self.nb, 19)
        return data[self.offset], np.asarray(s.joint_values, dtype=float).reshape(
            len(self.jnames), 3
        )
