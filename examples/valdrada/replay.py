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

"""One-way observer of Sim2 physics. The controller cannot read this recording."""

from dataclasses import asdict
import json
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from dimos.sim2.streaming.backend import StreamingMujocoBackend
from dimos.sim2.streaming.geometry import PREFIX
from examples.valdrada.rover import WHEELS


class RecordingPlant(StreamingMujocoBackend):
    tick = 0
    distance = 0.0
    longest_gap = 0
    unsupported = 0
    peak_step = 0.0
    contact_steps = 0
    _published = -1
    timeline: list[dict[str, Any]]
    windows: list[dict[str, Any]]

    def step(self) -> None:
        pos = self.data.qpos[:2].copy()
        super().step()
        move = float(np.linalg.norm(self.data.qpos[:2] - pos))
        self.distance += move
        self.peak_step = max(move, self.peak_step)
        assert self.window is not None
        if not self.tick:
            self.timeline = []
            self.windows = []
            self.touched: set[str] = set()
        if len(self.windows) <= self.swaps:
            self._window()
        if self.data.ncon:
            self.contact_steps += 1
            self.unsupported = 0
        elif self.data.time > 1:
            self.unsupported += 1
            self.longest_gap = max(self.longest_gap, self.unsupported)
        if self.tick % 20 == 0:
            self._record()
        self.tick += 1

    def _window(self) -> None:
        assert self.window is not None
        self._center = (np.array(self.window.centers[0]) + self.config.origin[:2]).tolist()
        self.windows.append(dict(center=self._center, colliders=list(self.window.pieces.items())))
        names = [self.model.geom(i).name for i in range(self.model.ngeom)]
        self._wheels = {
            names.index(f"/world/chassis/{wheel}/tire"): n for n, wheel in enumerate(WHEELS)
        }
        self._ids = sorted(
            [i for i, name in enumerate(names) if not name.startswith(PREFIX)],
            key=lambda i: (not names[i].endswith("/hold"), names[i]),
        )
        self._geoms = [
            dict(
                name=names[i].removeprefix("/world/chassis/"),
                type=mj.mjtGeom(int(self.model.geom_type[i])).name[7:].lower(),
                size=self.model.geom_size[i].tolist(),
                rgba=self.model.geom_rgba[i].tolist(),
            )
            for i in self._ids
        ]

    def _record(self) -> None:
        assert self.window is not None
        d = self.data
        loads = np.zeros(4)
        force = np.empty(6)
        for i, (left, right) in enumerate(d.contact.geom):
            wheel, ground = (left, right) if left in self._wheels else (right, left)
            if wheel in self._wheels:
                mj.mj_contactForce(self.model, d, i, force)
                loads[self._wheels[wheel]] += force[0]
                if force[0] > 0:
                    self.touched.add(self.model.geom(int(ground)).name)
        pos = d.geom_xpos[self._ids] + self.config.origin
        quat = Rotation.from_matrix(d.geom_xmat[self._ids].reshape(-1, 3, 3)).as_quat(
            scalar_first=True
        )
        self.timeline.append(
            dict(
                t=round(d.time, 4),
                pose=np.column_stack((pos, quat)).round(7).tolist(),
                center=self._center,
                swaps=self.swaps,
                colliders=len(self.window.pieces),
                speed=round(float(np.linalg.norm(d.qvel[:2])), 4),
                distance=round(self.distance, 4),
                loads=loads.round(2).tolist(),
            )
        )

    def publish_latest(self, out: Path) -> int:
        """Atomically publish the last complete frame and its active surface set."""
        count = len(self.timeline)
        if count == 0:
            return 0
        last = self.timeline[count - 1]
        swap = last["swaps"]
        temp = out / "snapshot.tmp"
        if self._published != swap:
            patch = dict(swap=swap, **self.windows[swap])
            temp.write_text(
                json.dumps(patch, default=lambda x: x.round(7).tolist(), allow_nan=False)
            )
            temp.replace(out / "support.json")
            self._published = swap
        temp.write_text(json.dumps(dict(geoms=self._geoms, frames=[last]), allow_nan=False))
        temp.replace(out / "latest.json")
        return count

    def save(self, out: Path, status: dict[str, Any]) -> None:
        if not self.tick:
            return
        (out / "travel.json").write_text(
            json.dumps(
                dict(geoms=self._geoms, frames=self.timeline, half_extent=self.config.half_extent),
                allow_nan=False,
                separators=(",", ":"),
            )
        )
        with (out / "windows.tmp").open("w") as file:
            json.dump(
                self.windows,
                file,
                default=lambda v: v.round(7).tolist(),
                allow_nan=False,
                separators=(",", ":"),
            )
        # The local viewer uses this rename to detect a completed recording.
        (out / "windows.tmp").replace(out / "windows.json")
        report = dict(
            ticks=self.tick,
            elapsed_s=float(self.data.time),
            step_m_max=self.peak_step,
            distance_m=self.distance,
            contact_steps=self.contact_steps,
            longest_no_contact_after_settling_s=self.longest_gap * self.timestep,
            swaps=self.swaps,
            waits=self.waits,
            rejected=self.rejected,
            cache_hits=self.hits,
            min_margin_m=self.min_margin,
            settings=asdict(self.config),
            status=status,
            touched=sorted(self.touched),
            history=[asdict(item) for item in self.history],
        )
        (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
