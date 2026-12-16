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
"""What an environment provides and what a subject needs, checked before anything launches.

An environment declares its observation channels, the action spaces it accepts and what the
machine must have. A subject declares the channels it consumes and the action space it emits.
``check`` lists every way the two do not fit; ``unmet`` lists what the machine lacks.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from importlib.util import find_spec
import shutil
import subprocess
from typing import Literal

from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState

INSTRUCTION = "instruction"
JOINT_STATE = "joint_state"

Simulator = Literal["mujoco", "isaacsim", "habitat"]
SIMULATOR_PACKAGES: Mapping[Simulator, str] = {
    "mujoco": "mujoco",
    "isaacsim": "isaacsim",
    "habitat": "habitat_sim",
}


class ActionSpace(str, Enum):  # TODO(PY311): switch to enum.StrEnum
    JOINT_POSITION = "joint_position"
    JOINT_VELOCITY = "joint_velocity"
    EE_POSE_ABSOLUTE = "ee_pose_absolute"
    EE_POSE_DELTA = "ee_pose_delta"
    BASE_TWIST = "base_twist"
    TEXT = "text"
    TOOL_CALLS = "tool_calls"


@dataclass(frozen=True, kw_only=True)
class Channel:
    """One observation stream: a canonical name and the message type it carries."""

    name: str
    msg_type: type
    shape: tuple[int, ...] | None = None
    """``(height, width)`` of an image, ``(joints,)`` of a joint state. None is any."""


@dataclass(frozen=True, kw_only=True)
class Embodiment:
    name: str
    joint_names: tuple[str, ...]
    """In the order of the state and action vectors."""
    cameras: Mapping[str, tuple[int, int]] = field(default_factory=dict)
    """Channel name to ``(height, width)``."""

    def channels(self) -> tuple[Channel, ...]:
        return (
            Channel(name=INSTRUCTION, msg_type=str),
            Channel(name=JOINT_STATE, msg_type=JointState, shape=(len(self.joint_names),)),
            *(
                Channel(name=name, msg_type=Image, shape=size)
                for name, size in self.cameras.items()
            ),
        )


@dataclass(frozen=True, kw_only=True)
class Requirements:
    """What the machine must have to run an environment."""

    simulator: Simulator | None = None
    gpu_vram_gb: float = 0.0
    gpu_rtx: bool = False


@dataclass(frozen=True, kw_only=True)
class EnvironmentContract:
    provides: tuple[Channel, ...]
    accepts: tuple[ActionSpace, ...]
    embodiment: Embodiment | None = None
    requires: Requirements = Requirements()


@dataclass(frozen=True, kw_only=True)
class SubjectContract:
    consumes: tuple[Channel, ...]
    emits: ActionSpace
    embodiments: tuple[str, ...] = ()
    """Embodiment names it was trained for. Empty is any."""
    joint_names: tuple[str, ...] = ()
    """Joints it reads and commands, in any order. Empty is unchecked."""


TEXT_ENVIRONMENT = EnvironmentContract(
    provides=(Channel(name=INSTRUCTION, msg_type=str),),
    accepts=(ActionSpace.TEXT, ActionSpace.TOOL_CALLS),
)
"""A question over recorded data: an instruction in, an answer or tool calls out."""

TEXT_SUBJECT = SubjectContract(
    consumes=(Channel(name=INSTRUCTION, msg_type=str),), emits=ActionSpace.TEXT
)


@dataclass(frozen=True, kw_only=True)
class Host:
    simulators: frozenset[str]
    gpu_vram_gb: float
    gpu_rtx: bool

    @classmethod
    def probe(cls) -> Host:
        names, vram_gb = _gpus()
        return cls(
            simulators=frozenset(
                simulator
                for simulator, package in SIMULATOR_PACKAGES.items()
                if find_spec(package) is not None
            ),
            gpu_vram_gb=max(vram_gb, default=0.0),
            gpu_rtx=any("RTX" in name for name in names),
        )


class ContractError(ValueError):
    """A subject cannot run in an environment; ``mismatches`` lists every reason."""

    def __init__(self, subject: str, environment: str, mismatches: tuple[str, ...]) -> None:
        self.mismatches = mismatches
        reasons = "".join(f"\n  - {mismatch}" for mismatch in mismatches)
        super().__init__(f"{subject} cannot run on {environment}:{reasons}")


def mismatches(environment: EnvironmentContract, subject: SubjectContract) -> tuple[str, ...]:
    """Every way the subject does not fit the environment. Empty means it fits."""
    found: list[str] = []
    provided = {channel.name: channel for channel in environment.provides}
    for needed in subject.consumes:
        described = f"{needed.name} ({needed.msg_type.__name__})"
        channel = provided.get(needed.name)
        if channel is None:
            found.append(f"needs {described}, environment does not provide it")
        elif channel.msg_type is not needed.msg_type:
            found.append(f"needs {described}, environment provides {channel.msg_type.__name__}")
        elif None not in (needed.shape, channel.shape) and needed.shape != channel.shape:
            found.append(
                f"needs {needed.name} of shape {needed.shape}, environment provides {channel.shape}"
            )
    if subject.emits not in environment.accepts:
        accepted = ", ".join(environment.accepts) or "nothing"
        found.append(f"emits {subject.emits.value}, environment accepts {accepted}")
    if environment.embodiment:
        unknown = [
            name for name in subject.joint_names if name not in environment.embodiment.joint_names
        ]
        if unknown:
            found.append(
                f"needs joints {', '.join(unknown)}, {environment.embodiment.name} has no such joints"
            )
    embodiment = environment.embodiment.name if environment.embodiment else None
    if subject.embodiments and embodiment not in subject.embodiments:
        trained = ", ".join(subject.embodiments)
        found.append(f"trained for {trained}, environment is {embodiment or 'not a robot'}")
    return tuple(found)


def check(
    environment: EnvironmentContract,
    subject: SubjectContract,
    *,
    environment_name: str = "the environment",
    subject_name: str = "the subject",
) -> None:
    """Raise ContractError listing every mismatch."""
    found = mismatches(environment, subject)
    if found:
        raise ContractError(subject_name, environment_name, found)


def unmet(requirements: Requirements, host: Host) -> tuple[str, ...]:
    """Why this machine cannot run it. Empty means it can."""
    missing: list[str] = []
    if requirements.simulator is not None and requirements.simulator not in host.simulators:
        missing.append(f"needs the {requirements.simulator} simulator")
    if requirements.gpu_rtx and not host.gpu_rtx:
        missing.append("needs an RTX GPU")
    if requirements.gpu_vram_gb > host.gpu_vram_gb:
        missing.append(
            f"needs a GPU with {requirements.gpu_vram_gb:g} GB, this machine has "
            f"{host.gpu_vram_gb:g} GB"
        )
    return tuple(missing)


def _gpus() -> tuple[list[str], list[float]]:
    """Name and memory in GB of each NVIDIA GPU; empty lists without ``nvidia-smi``."""
    if shutil.which("nvidia-smi") is None:
        return [], []
    try:
        listing = subprocess.run(
            ["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader,nounits"],
            capture_output=True,
            text=True,
            check=True,
            timeout=10,
        ).stdout
    except (subprocess.SubprocessError, OSError):
        return [], []
    names: list[str] = []
    vram_gb: list[float] = []
    for line in listing.splitlines():
        name, _, megabytes = line.rpartition(",")
        try:
            vram_gb.append(float(megabytes) / 1024)
        except ValueError:
            continue
        names.append(name.strip())
    return names, vram_gb
