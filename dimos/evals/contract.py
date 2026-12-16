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
"""Whether a subject can run in an environment, checked before anything launches.

Nothing here restates what a module already declares. A subject names its module; what it
needs is that module's ``In[...]`` streams and module references. An environment names its
blueprints; what it provides is their modules' ``Out[...]`` streams. Only what types cannot say
is declared: which inputs must be connected, array shapes, joint names, and what the machine
must have. ``check`` lists every way the two do not fit; ``unmet`` lists what the machine lacks.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from importlib.util import find_spec
import shutil
import subprocess
from typing import TYPE_CHECKING, Any, Literal

from dimos.core.coordination.blueprints import BlueprintAtom
from dimos.spec.utils import is_spec, spec_structural_compliance

if TYPE_CHECKING:
    from dimos.core.module import ModuleBase

Simulator = Literal["mujoco", "isaacsim", "habitat"]
SIMULATOR_PACKAGES: dict[Simulator, str] = {
    "mujoco": "mujoco",
    "isaacsim": "isaacsim",
    "habitat": "habitat_sim",
}


@dataclass(frozen=True, kw_only=True)
class Embodiment:
    name: str
    joint_names: tuple[str, ...]
    shapes: Mapping[str, tuple[int, ...]] = field(default_factory=dict)
    """Stream name to the shape of what it carries, e.g. ``(height, width)`` of an image."""


@dataclass(frozen=True, kw_only=True)
class Requirements:
    """What the machine must have to run an environment."""

    simulator: Simulator | None = None
    gpu_vram_gb: float = 0.0
    gpu_rtx: bool = False


@dataclass(frozen=True, kw_only=True)
class EnvironmentContract:
    blueprint: tuple[str, ...] = ()
    """Registered blueprints it launches. A live environment fills this in from its config."""
    embodiment: Embodiment | None = None
    requires: Requirements = Requirements()


@dataclass(frozen=True, kw_only=True)
class SubjectContract:
    module: type[ModuleBase]
    """The module the subject adds. Its stream and reference types are what it needs."""
    inputs: tuple[str, ...]
    """Which of the module's ``In`` streams must be connected. The rest are optional."""
    shapes: Mapping[str, tuple[int, ...]] = field(default_factory=dict)
    joint_names: tuple[str, ...] = ()
    """Joints it reads and commands, in any order. Empty is unchecked."""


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
    module = subject.module.__name__
    if not environment.blueprint:
        return (f"{module} needs a running robot stack, the environment launches none",)
    try:
        modules, published = _stack(environment.blueprint)
    except Exception:
        # ponytail: a blueprint that cannot be read here is left to the launch to report.
        return ()
    stack = " + ".join(environment.blueprint)
    needs = BlueprintAtom.create(subject.module, {})
    wanted = {stream.name: stream.type for stream in needs.streams}
    found: list[str] = []
    for name in subject.inputs:
        described = f"{name} ({wanted[name].__name__})"
        if name not in published:
            found.append(f"needs {described}, no module in {stack} publishes it")
        elif not issubclass(published[name], wanted[name]):
            found.append(f"needs {described}, {stack} publishes {published[name].__name__}")
    for reference in needs.module_refs:
        if not reference.optional and not any(
            _satisfies(module_class, reference.spec) for module_class in modules
        ):
            found.append(f"needs a module implementing {reference.spec.__name__}, {stack} has none")
    embodiment = environment.embodiment
    for name, shape in subject.shapes.items():
        provided = embodiment.shapes.get(name) if embodiment else None
        if provided is not None and provided != shape:
            found.append(f"needs {name} of shape {shape}, environment provides {provided}")
    if embodiment:
        unknown = [name for name in subject.joint_names if name not in embodiment.joint_names]
        if unknown:
            found.append(f"needs joints {', '.join(unknown)}, {embodiment.name} has no such joints")
    return tuple(found)


def _stack(blueprints: tuple[str, ...]) -> tuple[list[type], dict[str, type]]:
    """The modules of registered blueprints and the type of each stream they publish."""
    from dimos.robot.get_all_blueprints import get_by_name

    modules: list[type] = []
    published: dict[str, type] = {}
    for blueprint in blueprints:
        loaded: Any = get_by_name(blueprint)
        solid = loaded.solidify() if hasattr(loaded, "solidify") else loaded
        for atom in solid.active_blueprints:
            modules.append(atom.module)
            for stream in atom.streams:
                wired = solid.remapping_map.get((atom.name, stream.name), stream.name)
                if stream.direction != "in" and isinstance(wired, str):
                    published[wired] = stream.type
    return modules, published


def _satisfies(module: type, spec: type) -> bool:
    if is_spec(spec):
        return bool(spec_structural_compliance(module, spec))
    return issubclass(module, spec)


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
