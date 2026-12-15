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

"""Frozen fixed-arm generalization cases for the existing autoresearch bridge.

Use a separate configured transport bus from any interactive stack. No changes
are made to the generic evaluator, transport, coordinator or arm blueprint.
"""

from dataclasses import replace
import json
from pathlib import Path
import tempfile

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, TypeAdapter

from dimos.autoresearch.artifact import RuntimeRequirements, pack_candidate
from dimos.evals.agents.raw_arm import RUNTIME, ArmCandidate, arm_contract, candidate_config
from dimos.evals.autoresearch import Development, Practice, Proposal
from dimos.evals.environments.arm_transfer import (
    ArmTransferEnvironment,
    check_target,
    grade_arm_transfer,
)
from dimos.evals.types import EvalCase
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH

# V1's two failing nominal poses penetrate the basket by 10 and 20 mm.
# Keep the first positive control and use new targets for both reserve cases.
SUITE = [
    EvalCase(
        id=f"xarm_transfer_v2_{split}_{index}",
        inputs="Pick the cylinder, move it to the declared target, open the gripper and retract.",
        environment=ArmTransferEnvironment(
            blueprint=["xarm-sim"],
            raw_bridge=True,
            raw_guide="Raw arm twist in world metres/second and radians/second; gripper0closed1open",
            scene=XARM7_SIM_PATH,
            target=target,
            tracked_bodies=("orange_cylinder",),
            launch_timeout_s=60,
            ready_streams=("coordinator_joint_state",),
            module_env={
                "MUJOCOSIMMODULE__ENABLE_COLOR": "false",
                "MUJOCOSIMMODULE__ENABLE_DEPTH": "false",
                "MUJOCOSIMMODULE__ENABLE_POINTCLOUD": "false",
            },
        ),
        grade=grade_arm_transfer,
        tags=frozenset({"xarm", split}),
        timeout_s=90,
    )
    for split, targets in (
        ("dev", ((0.54, 0.18, 0.15), (0.56, 0.29, 0.15))),
        ("heldout", ((0.55, 0.19, 0.15), (0.58, 0.26, 0.15))),
    )
    for index, target in enumerate(targets)
]


class Target(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)
    body: str = Field(min_length=1)
    target: tuple[FiniteFloat, FiniteFloat, FiniteFloat]


def load_cases(data: bytes) -> list[EvalCase]:
    """Change the physical task while keeping the existing blueprint and grader."""
    plan = TypeAdapter(dict[str, list[Target]]).validate_json(data)
    if set(plan) != {"dev", "heldout"} or not all(plan.values()):
        raise ValueError("Require development and reserved arm targets")
    seen = set()
    result = []
    template = SUITE[0]
    assert isinstance(template.environment, ArmTransferEnvironment)
    for split, goals in plan.items():
        for i, goal in enumerate(goals):
            if goal in seen:
                raise ValueError("Repeated arm target")
            seen.add(goal)
            cfg = template.environment.config.model_copy(
                update={"body": goal.body, "target": goal.target, "tracked_bodies": (goal.body,)}
            )
            check_target(cfg)
            result.append(
                replace(
                    template,
                    id=f"arm_{split}_{i}_{goal.body}",
                    inputs=f"Pick {goal.body}, place it at the declared target, open and retract.",
                    environment=ArmTransferEnvironment(**cfg.model_dump()),
                    tags=frozenset({"xarm", split}),
                )
            )
    return result


def placement_repair(program: ArmCandidate, residuals: list[float]) -> ArmCandidate | None:
    """Relieve only the downward travel that repeatedly stalled while placing."""
    if not residuals or min(residuals) <= 0.003:
        return None
    relief = min(program.tcp_below_center, program.place_relief_m + max(residuals) + 0.003)
    if relief <= program.place_relief_m:
        return None
    return ArmCandidate.model_validate({**program.model_dump(), "place_relief_m": relief})


def propose(history: tuple[Development, ...], revision: str, lockfile: Path) -> Proposal | None:
    """Use recorded object motion to separate missed lifts from transport failures."""
    program = ArmCandidate()
    reason = "Start from the installed cylinder program on the declared targets."
    if history:
        if len(history) >= 3:
            return None
        parent = max(history, key=lambda h: sum(t.score for t in h.trials))
        with candidate_config(parent.artifact) as candidate:
            program = candidate
        lifted = []
        blocked: list[float] = []
        for row in parent.trials:
            if row.score:
                continue
            files = row.evidence["artifacts"]
            assert isinstance(files, dict)
            task, record = files["task"], files["recording"]
            assert isinstance(task, dict) and isinstance(record, dict)
            assert isinstance(task["path"], str) and isinstance(record["path"], str)
            result = files["program"]
            assert isinstance(result, dict) and isinstance(result["path"], str)
            execution = json.loads(Path(result["path"]).read_bytes())
            stall = execution["stalled"]
            if execution["failure"]:
                if (
                    not stall
                    or stall["stage"] not in ("place", "grasp height")
                    or stall["span_m"] > 0.003
                ):
                    return None
                if stall["stage"] == "place":
                    blocked.append(-float(stall["remaining_m"][2]))
            body = json.loads(Path(task["path"]).read_bytes())["body"]
            with SqliteStore(path=Path(record["path"]), read_only=True) as store:
                z = [
                    pose.translation.z
                    for sample in store.streams["body_poses"]
                    for pose in sample.data.transforms
                    if pose.child_frame_id == body
                ]
            if not z:
                return None
            lifted.append(max(z) - z[0] >= 0.05)
        if not lifted:
            return None
        with candidate_config(history[-1].artifact) as last:
            if blocked and all(lifted):
                # Correct from the program that produced the measured error.
                revised = placement_repair(program, blocked)
                if revised is None:
                    return None
                reason = f"Placement stalled above goal. Reduce the downward stroke by {1000 * (revised.place_relief_m - program.place_relief_m):.1f} mm while preserving the grasp."
                patch = {"place_relief_m": revised.place_relief_m}
            elif not all(lifted):
                reason = "No verified lift. Reduce the downward tool offset to clear the support."
                patch = {"tcp_below_center": max(0.01, last.tcp_below_center - 0.008)}
            else:
                reason = "Recorded lift but failed delivery. Reduce transport speed to limit slip."
                patch = {"speed": max(0.04, last.speed - 0.01)}
        program = ArmCandidate.model_validate({**program.model_dump(), **patch})
        for item in history:
            with candidate_config(item.artifact) as prior:
                if program == prior:
                    return None
    with tempfile.TemporaryDirectory() as name:
        root = Path(name)
        code, contract = root / "program.json", root / "contract.json"
        code.write_text(program.model_dump_json())
        contract.write_bytes(arm_contract())
        artifact = root / "candidate.zip"
        pack_candidate(
            artifact,
            {"program.json": code, "contract.json": contract, "environment.lock": lockfile},
            runtime=RUNTIME,
            entrypoint="program.json",
            contract="contract.json",
            requirements=RuntimeRequirements.installed(
                "dimos", "numpy", "scipy", "mujoco", "pydantic", "eclipse-zenoh"
            ),
            source_revision=revision,
        )
        return Proposal(reason, artifact.read_bytes())


PRACTICE = Practice(agent="dimos.evals.agents.raw_arm", propose=propose)
