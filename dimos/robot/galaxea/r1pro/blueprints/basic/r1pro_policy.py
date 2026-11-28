# Copyright 2025-2026 Dimensional Inc.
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

"""Experimental real R1 Pro policy deployment; see POLICY_DEPLOY.md."""

import os
from pathlib import Path

from dimos.control.contract.limits import limits
from dimos.core.core import rpc
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_mujoco_policy import (
    R1ProPolicyCoordinator,
    policy_graph,
)
from dimos.robot.galaxea.r1pro.connection import (
    R1PRO_UPPER_BODY_JOINTS,
    R1ProConnection,
    R1ProConnectionConfig,
)
from dimos.robot.galaxea.r1pro.policy_task import (
    FEEDBACK_TIMEOUT_S,
    POSITION_COMMAND_MARGIN_RAD,
    TASK_TYPE,
    R1ProPolicyTask,
)


def _checkpoint() -> str:
    path = os.environ.get("R1PRO_POLICY_ONNX", "").strip()
    if not path or not Path(path).expanduser().is_file():
        raise ValueError("R1PRO_POLICY_ONNX must explicitly name an existing R1 Pro ONNX file")
    return path


class R1ProRealPolicyCoordinator(R1ProPolicyCoordinator):
    @rpc
    def build(self) -> None:
        _checkpoint()  # Fail before the framework starts any module.
        super().build()

    def _new_policy(self, cfg):
        (declaration,) = self.config.connections
        if declaration.send_idle_holds:
            raise ValueError("The real policy must not send idle holds")
        return R1ProPolicyTask(
            cfg.name, _checkpoint(), cfg.priority, hardware_limits=limits(declaration)
        )

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        # Called under the hardware lock. Serialize final admission with input
        # callbacks (release/timeout) and the inherited E-stop publication gate.
        with self._task_lock:
            task = self._tasks.get(TASK_TYPE)
            if isinstance(task, R1ProPolicyTask) and task.admit_write(values):
                super()._publish_command(robot, values)


def real_policy(*, boot_vendor_stack=False, diagnostic_tap=False):
    return policy_graph(
        R1ProConnection,
        R1ProRealPolicyCoordinator,
        R1ProConnectionConfig(
            boot_vendor_stack=boot_vendor_stack,
            diagnostic_tap=diagnostic_tap,
            enable_head_depth=False,
            policy_timeout_s=FEEDBACK_TIMEOUT_S,
            send_idle_holds=False,
            position_command_margins=dict.fromkeys(
                R1PRO_UPPER_BODY_JOINTS, POSITION_COMMAND_MARGIN_RAD
            ),
        ),
        jaw_hold_s=0.12,
    ).global_config(
        transport="zenoh",
        viewer="none",
        build_native=False,
        n_workers=3,
        zenoh_domain="r1pro-real-policy",
        zenoh_scout_addr="239.77.38.97:17697",
    )


r1pro_policy = real_policy()
