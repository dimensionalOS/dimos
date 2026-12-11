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
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.hardware.hardware_module import HardwareModule
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.sim2.mujoco.backend import MujocoBackend
from dimos.sim2.mujoco.names import resolve
from dimos.sim2.sim import JointCommand, SimulatedRobotSpec, compose_usds, meeting


def arm_contacts(model: mujoco.MjModel, data: mujoco.MjData) -> list[dict[str, Any]]:
    """Current solved contacts involving an arm, including torso and fixtures."""
    result = []
    for index, contact in enumerate(data.contact):
        bodies = [model.body(int(body)).name for body in model.geom_bodyid[contact.geom]]
        if not any(
            name.startswith("main/")
            and any(part in name for part in ("shoulder", "elbow", "wrist", "hand/"))
            for name in bodies
        ):
            continue
        wrench = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, wrench)
        result.append(
            {
                "bodies": bodies,
                "distance": float(contact.dist),
                "normal_force_n": float(wrench[0]),
                "position": contact.pos.tolist(),
            }
        )
    return result


def hold_grippers(
    model: mujoco.MjModel, data: mujoco.MjData, opening: float
) -> tuple[JointCommand, ...]:
    """Constant-opening physics fixture using declared Dex calibration/gains.

    Initializes the fingers at the held target. This does not test the driver's
    open/close motion or operator buttons; those need separate acceptance.
    """
    if not np.isfinite(opening) or not 0 <= opening <= 1:
        raise ValueError("Gripper fixture opening must be finite and in [0, 1]")
    commands = []
    for side in ("left", "right"):
        config = Dex1Config(side=side)
        calibration = config.calibration
        position = calibration.finger_position(calibration.opening_position(opening))
        namespace = f"main/{side}_hand"
        joints = ("finger_1_joint", "finger_2_joint")
        for joint in joints:
            data.qpos[model.jnt_qposadr[model.joint(f"{namespace}/{joint}").id]] = position
        scale = 2 * calibration.meters_per_radian**2
        commands.append(
            JointCommand(
                namespace,
                joints,
                position=(position,) * 2,
                velocity=(0.0, 0.0),
                effort=(0.0, 0.0),
                kp=(config.kp / scale,) * 2,
                kd=(config.kd / scale,) * 2,
            )
        )
    return tuple(commands)


@dataclass(frozen=True)
class G1Plant:
    backend: MujocoBackend
    joint_q: NDArray[np.int32]
    joint_v: NDArray[np.int32]
    body_ids: tuple[int, ...]
    scene_sha256: str


def apartment_plant(resources: ExitStack, *, contact_rate_hz: float = 0.0) -> G1Plant:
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
            overrides = (
                {"contact_rate_hz": contact_rate_hz} if issubclass(atom.module, G1BodySim) else {}
            )
            part = atom.module(**{**atom.kwargs, **overrides})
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
