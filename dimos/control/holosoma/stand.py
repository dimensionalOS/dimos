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


"""Supported standing for the pinned GlobalMocap checkpoint.

The upstream live-model API runs the tracker. Its standalone runner also
has a stiff posture stage, which callers of the live API must provide.
"""

from dataclasses import replace
from math import ceil

from holosoma_inference.config.config_types.tracker import TrackerTaskConfig
from holosoma_inference.config.config_values.tracker import g1_29dof_holosoma_global
import numpy as np

from dimos.control.holosoma.policy import (
    CONTROL_RATE,
    JOINT_NAMES,
    FloatArray,
    MotorTargets,
    finite,
)
from dimos.robot.unitree.g1.policy_commands import posture_ramp


class StandRamp:
    """Hold the startup pose until the operator explicitly engages stationary tracking."""

    def __init__(self, default_q: FloatArray) -> None:
        preset = g1_29dof_holosoma_global
        robot, task = preset.robot, preset.task
        if (
            not isinstance(task, TrackerTaskConfig)
            or tuple(robot.dof_names) != JOINT_NAMES
            or task.rl_rate != CONTROL_RATE
            or task.init_ramp_gains != "stiff"
            or task.init_ramp_steps != 1000
        ):
            raise ValueError("Check the installed Holosoma Global standing preset")
        self.steps = int(task.init_ramp_steps)
        q = finite(np.asarray(robot.stiff_startup_pos), (29,), "standing posture")
        kp = finite(np.asarray(robot.stiff_startup_kp), (29,), "standing stiffness")
        kd = finite(np.asarray(robot.stiff_startup_kd), (29,), "standing damping")
        if not np.allclose(default_q, q, rtol=0, atol=1e-6) or np.any(kp <= 0) or np.any(kd <= 0):
            raise ValueError("Standing pose or PD gains incompatible with GlobalMocap")
        self.hold = MotorTargets(default_q.copy(), np.zeros(29), np.zeros(29), kp, kd)
        self.start: FloatArray | None = None
        self.step = 0
        self.blend_steps = 0
        self.blend_step: int | None = None

    @property
    def stage(self) -> str:
        if self.start is None:
            return "preview"
        if self.step <= self.steps:
            return "aligning"
        if self.blend_step is None:
            return "holding"
        if self.blend_step <= self.blend_steps:
            return "blending"
        return "tracking"

    def begin(self, measured: FloatArray, seconds: float) -> None:
        if self.start is not None or not np.isfinite(seconds) or seconds < 3.0:
            raise ValueError("Supported standing requires one deliberate, slow activation")
        self.blend_steps = ceil(seconds * CONTROL_RATE)
        self.start = finite(measured, (29,), "starting posture").copy()

    def engage(self) -> None:
        if self.stage != "holding":
            raise ValueError("Complete the standing ramp before starting the tracker")
        self.blend_step = 0

    def command(self, policy: MotorTargets) -> MotorTargets:
        """Advance only on fresh ticks. The first target has zero position error."""
        if self.start is None:
            raise ValueError("Standing posture has not been activated")
        hold = self.hold
        if self.step <= self.steps:
            target, _ = posture_ramp(self.start, hold.q, self.step, self.steps)
            self.step += 1
            return replace(hold, q=target)
        if self.blend_step is None:
            return hold
        if self.blend_step > self.blend_steps:
            return policy
        u = self.blend_step / self.blend_steps
        self.blend_step += 1
        weight = u**3 * (10 + u * (-15 + 6 * u))
        # Blend the two PD laws at the *same* measured q and dq. Interpolating
        # target angles alone jumps the torque when the gains change.
        kp = (1 - weight) * hold.kp + weight * policy.kp
        kd = (1 - weight) * hold.kd + weight * policy.kd
        return MotorTargets(
            q=((1 - weight) * hold.kp * hold.q + weight * policy.kp * policy.q) / kp,
            dq=weight * policy.kd * policy.dq / kd,
            tau=weight * policy.tau,
            kp=kp,
            kd=kd,
        )
