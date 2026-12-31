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


"""Resolve mounted free bases and initial servo targets once at load."""

from __future__ import annotations

from collections.abc import Sequence

import cbor2
import mujoco

from dimos.sim2.cbor import NamedCbor
from dimos.sim2.constants import WORLD_PATH
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.mujoco.names import resolve, resolved, short_names
from dimos.sim2.physics.drives import UsdDrive, usd_drives
from dimos.sim2.projection import LAYOUT
from dimos.utils.usd_utils.pxr import frame_name

SCALAR_JOINTS = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


class Mounts:
    """Metadata for one compiled model. The live MjData stays on the physics owner."""

    def __init__(
        self,
        model: mujoco.MjModel,
        simulated: Sequence[SimulatedRobot],
        joint_ids: tuple[str, ...],
    ) -> None:
        self.model = model
        self._robots = {robot.robot_id: robot for robot in simulated}
        self._roots = self._entity_roots()
        self._joint_owners: dict[str, str] = {}
        self.held: set[str] = set()
        for joint in joint_ids:
            owners = [robot for robot in self._robots if joint.startswith(robot + "/")]
            if owners:
                self._joint_owners[joint] = max(owners, key=len)
        self.layout = NamedCbor(
            WORLD_PATH,
            LAYOUT,
            cbor2.dumps(
                [[name, body - 1, name in self._robots] for name, body in self._roots.items()]
            ),
        )
        self.initial: dict[str, UsdDrive] = {}
        for robot in simulated:
            for joint, drive in usd_drives(
                robot.model.usd, robot.model.asset_root, key=frame_name
            ).items():
                found = resolved(list(joint_ids), f"{robot.robot_id}/{joint}")
                if found is not None:
                    self.initial[found] = drive
        self.reset()

    def reset(self) -> None:
        self.held = {
            robot.robot_id for robot in self._robots.values() if robot.held_until_commanded
        }

    def commanded(self, names: list[str]) -> None:
        for name in names:
            if name in self._joint_owners:
                self.held.discard(self._joint_owners[name])

    def _entity_roots(self) -> dict[str, int]:
        model = self.model
        bodies = [model.body(body).name for body in range(model.nbody)]
        # A root link is its prim path (toy/Geometry/base); the world names it under its robot (dog/base).
        roots = {
            robot_id: model.body(resolve(bodies, f"{robot_id}/{r.model.root_link}")).id
            for robot_id, r in self._robots.items()
        }
        robot_roots = set(roots.values())
        # The mount body a robot hangs off (freed, so jointed) is the robot's, not an object that would shorten to the robot's own name.
        holders = {int(model.body_rootid[body]) for body in robot_roots}
        jointed = set(model.body_rootid[model.jnt_bodyid])
        objects = [
            body
            for body in range(1, model.nbody)
            if model.body_parentid[body] == 0
            and body not in robot_roots
            and body not in holders
            and body in jointed
        ]
        names = [model.body(body).name or f"body{body}" for body in objects]
        short = short_names(names)
        for body, name in zip(objects, names, strict=True):
            # And never let an object take a robot's name, whatever it is called.
            if short[name] not in roots:
                roots[short[name]] = body
        return roots
