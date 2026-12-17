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


"""Split packing commands between gravity feedforward and position control.

Use the same joint travel and effort intervals as the simulated plant.
"""

from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.manip_config import G1_MANIPULATION_MODEL
from dimos.robot.unitree.g1.motion_reference import FloatArray, MotorTargets, finite, quaternion

if TYPE_CHECKING:
    from pinocchio import pinocchio_pywrap_default as pinocchio
else:
    import pinocchio

_ANKLE_NM = 12.0
_SWING_CLEARANCE_M = 0.045
_ANKLES = [G1_JOINT_NAMES.index(f"g1/{side}_ankle_pitch") for side in ("left", "right")]
_WAIST = G1_JOINT_NAMES.index("g1/waist_yaw")


def _project(
    command: MotorTargets,
    position: FloatArray,
    velocity: FloatArray,
    support: FloatArray,
    travel: FloatArray,
    effort: FloatArray,
) -> MotorTargets:
    """Preserve the PD law up to the plant's joint force limits."""
    kp, kd = command.kp, command.kd
    damping = (command.dq - velocity) * kd
    demand = np.clip(kp * (command.q - position) + damping + command.tau, *effort.T)
    feed = np.clip(command.tau + support, *effort.T)
    free = position + (demand - damping - feed) / kp
    target = np.clip(free, *travel.T)
    # When position is at a stop, the remaining torque belongs in feedforward.
    feed += kp * (free - target)
    if not np.all((effort[:, 0] <= feed) & (feed <= effort[:, 1])):
        raise ValueError("No packing setpoint satisfies joint travel and effort")
    return MotorTargets(target, command.dq, feed, kp, kd)


class PackingSupport(PinocchioFK):
    """Own a separate URDF instance for the variable gravity direction, local to one pilot."""

    def __init__(self) -> None:
        super().__init__(G1_MANIPULATION_MODEL, G1_JOINT_NAMES, "pelvis", ())
        self._ankle_ids = [self._model.getJointId(G1_JOINT_NAMES[i]) for i in _ANKLES]
        self._mass = pinocchio.computeTotalMass(self._model)

    def estimate(self, position: FloatArray, orientation: FloatArray) -> FloatArray:
        """Estimate static support from measured joints and pelvis attitude alone.

        Model the upper body as a chain rooted at the pelvis. At the ankles
        approximate the pitch moment of the robot's weight about the support
        centre. Split it evenly at equal heights and fade out the elevated foot.
        This assumes level ground and ignores the unknown payload and inertia.
        """
        q = self._neutral.copy()
        q[self._indices] = finite(position, (len(G1_JOINT_NAMES),), "packing joints")
        attitude = Rotation.from_quat(quaternion(orientation, "pelvis attitude"), scalar_first=True)
        gravity = attitude.inv().apply([0.0, 0.0, -9.81])
        model, data = self._model, self._data
        with self._lock:
            model.gravity.linear = gravity
            bias = np.array(
                pinocchio.computeGeneralizedGravity(model, data, q)[self._velocity_indices]
            )
            bias[:_WAIST] = 0
            # The gravity pass alone can leave oMi at the preceding sample.
            # Evaluate the centre of mass at this q before reading ankle axes.
            com = pinocchio.centerOfMass(model, data, q)
            origin = np.array([data.oMi[k].translation for k in self._ankle_ids])
            axes = np.array([data.oMi[k].rotation[:, 1] for k in self._ankle_ids])
            force = self._mass * gravity
            up = -force / np.linalg.norm(force)
            heights = (origin - origin.mean(axis=0)) @ up
            weights = 0.5 - np.clip(heights / _SWING_CLEARANCE_M, -0.5, 0.5)
            moment = axes @ np.cross(com - weights @ origin, force)
            bias[_ANKLES] = np.clip(weights * moment, -_ANKLE_NM, _ANKLE_NM)
            return bias

    def command(
        self,
        command: MotorTargets,
        position: FloatArray,
        velocity: FloatArray,
        orientation: FloatArray,
        travel: FloatArray,
        effort: FloatArray,
    ) -> MotorTargets:
        return _project(
            command, position, velocity, self.estimate(position, orientation), travel, effort
        )
