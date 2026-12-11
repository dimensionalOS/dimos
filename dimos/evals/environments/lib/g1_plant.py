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

"""The existing G1 apartment composition, owned by an isolated eval lifecycle."""

from contextlib import ExitStack
from dataclasses import dataclass
import hashlib

import numpy as np
from numpy.typing import NDArray

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES
from dimos.hardware.hardware_module import HardwareModule
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.sim2.mujoco.backend import MujocoBackend
from dimos.sim2.mujoco.names import resolve
from dimos.sim2.sim import SimulatedRobotSpec, compose_usds, meeting


@dataclass(frozen=True)
class G1Plant:
    backend: MujocoBackend
    joint_q: NDArray[np.int32]
    joint_v: NDArray[np.int32]
    body_ids: tuple[int, ...]
    scene_sha256: str


def apartment_plant(resources: ExitStack) -> G1Plant:
    """Compose declared hardware, including Dex/camera masses, without workers.

    Register each resource immediately, so the environment can also close a
    partial construction. This is physics-only; it does not render cameras or
    provide operator, transport, or real-time acceptance.
    """
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "mujoco", "policy": "holosoma_local", "scene": "kitchen_living"}
    )
    parts = []
    for atom in blueprint.blueprints:
        if issubclass(atom.module, HardwareModule):
            part = atom.module(**atom.kwargs)
            resources.callback(part.stop)
            parts.append(part)
    world = compose_usds([(part.local_usd(), part.attached_to()) for part in parts])
    simulated = [part.simulated_robot() for part in meeting(SimulatedRobotSpec, parts)]
    backend = MujocoBackend(world, simulated)
    resources.callback(backend.close)
    model = backend.model
    body_names = [model.body(i).name for i in range(model.nbody)]
    body_ids = tuple(model.body(resolve(body_names, f"main/{name}")).id for name in KEYPOINT_NAMES)
    joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
    return G1Plant(
        backend,
        model.jnt_qposadr[joints],
        model.jnt_dofadr[joints],
        body_ids,
        hashlib.sha256(world.usd.encode()).hexdigest(),
    )
