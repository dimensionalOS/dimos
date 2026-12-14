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

"""The robot API's method names, results and exceptions, shared by RobotUseModule and the
cell worker.

Units are metres and degrees. Positions are world ``[x, y, z]``, z up; the robot's
description (``RobotUseConfig.description``) says where its table and arms are.
"""

from collections.abc import Iterator
from dataclasses import asdict, dataclass, field, fields
from typing import Any, TypeVar

import numpy as np

T = TypeVar("T")

#: The robot API methods offered to the agent (``RobotUseModule`` RPCs, documented in profile/SKILL.md).
PUBLIC_METHODS = (
    "task", "state", "look", "image", "show", "find", "measure", "locate", "to_world",
    "to_pixel", "camera", "goto", "check", "gripper", "grasp", "home", "wait",
)  # fmt: skip
#: Robot API methods the agent's code calls through its robot proxy, not offered to the agent.
INTERNAL_METHODS = ("camera_models",)
#: Robot API methods that move the robot: each holds the movement capability while it runs.
MOVING_METHODS = ("goto", "gripper", "home", "wait")


def _round(value: Any) -> Any:
    if isinstance(value, float):
        return round(value, 4)
    if isinstance(value, (list, tuple)):
        return type(value)(_round(v) for v in value)
    if isinstance(value, dict):
        return {k: _round(v) for k, v in value.items()}
    return value


class _Result:
    def __repr__(self) -> str:
        parts = []
        for item in fields(self):  # type: ignore[arg-type]
            value = getattr(self, item.name)
            if item.name.startswith("_") or value in (None, [], {}, ""):
                continue
            parts.append(f"{item.name}={_round(value)!r}")
        return f"{type(self).__name__}({', '.join(parts)})"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)  # type: ignore[call-overload,no-any-return]


@dataclass(repr=False)
class Move(_Result):
    """How a motion ended.

    ok: reached (or ended in expected contact). blocked: stopped by something.
    stop: reached | stalled | diverging | short | dropped | contact.
    """

    arm: str
    ok: bool
    stop: str
    blocked: bool
    steps: int
    error_mm: float
    error_deg: float
    lag_mm: float
    tip: list[float]
    steps_left: int | None
    warnings: list[str] = field(default_factory=list)


@dataclass(repr=False)
class DryRunResult(_Result):
    arm: str
    reachable: bool
    path: str | None
    steps: int
    home_steps: int
    reason: str = ""
    gap_to_other_arm_m: float | None = None
    pitch: float | None = None


@dataclass(repr=False)
class Grip(_Result):
    """Gripper result: ``width`` is the settled opening reading (0 closed .. 1 open)."""

    arm: str
    width: float
    holding: bool
    steps: int


@dataclass(repr=False)
class Grasp(_Result):
    """How ``grasp`` went.

    holding: the gripper closed on something. tip: where the grasp point closed.
    above_bottom_m: how far that is above the object's bottom (carry it at a known height).
    corrections_mm: how far each look from above moved the arm over the object.
    thing: the object as measured from above, last.
    """

    arm: str
    holding: bool
    tip: list[float]
    above_bottom_m: float
    corrections_mm: list[float]
    thing: Thing
    steps: int
    steps_left: int | None
    warnings: list[str] = field(default_factory=list)


@dataclass(repr=False)
class Snapshot(_Result):
    """A set of camera pictures taken at one step; ``id`` names it in later calls."""

    id: int
    step: int
    cameras: list[str]


@dataclass(repr=False)
class Mask(_Result):
    """An object outline found in one picture.

    id: use it with ``measure``. center/box are pixels ``(u, v)`` (u right, v down).
    """

    id: int
    label: str
    camera: str
    snapshot: int
    score: float
    center_px: list[float]
    box_px: list[float]
    area_px: int


@dataclass(repr=False)
class Thing(_Result):
    """An object measured in 3-D from its outlines in several views.

    center: middle of the measured volume. size: extent along ``yaw`` (length), across it
    (width) and height. top_z / bottom_z: highest and lowest points. views: cameras used.
    single_view: True means one camera saw it: its height comes from ``height_from`` and its
    place rests on that height. height_from: "views" (carved from several cameras), "depth"
    (a depth camera), "given" (the ``height=`` you passed) or "guess" (about as tall as wide).
    gap_mm: how badly the views disagree. shape: "box" or "round" (cylinder, bowl, cup);
    diameters: a round object's [bottom, top] diameters.
    """

    label: str
    center: list[float]
    size: list[float]
    yaw_deg: float
    top_z: float
    bottom_z: float
    views: list[str]
    single_view: bool
    gap_mm: float | None = None
    shape: str = ""
    diameters: list[float] | None = None
    warnings: list[str] = field(default_factory=list)
    height_from: str = ""
    masks: list[int] = field(default_factory=list)


@dataclass(repr=False)
class Spot(_Result):
    """A world point from a pixel; ``source`` says how its depth was decided."""

    xyz: list[float]
    source: str
    warnings: list[str] = field(default_factory=list)

    # A Spot also behaves as its point: ``x, y, z = spot``, ``spot[0]``, ``np.array(spot)``.
    def __iter__(self) -> Iterator[float]:
        return iter(self.xyz)

    def __getitem__(self, index: int) -> float:
        return self.xyz[index]

    def __len__(self) -> int:
        return 3

    def __array__(self, dtype: Any = None, copy: bool | None = None) -> np.ndarray:
        return np.asarray(self.xyz, dtype=dtype)


@dataclass(repr=False)
class ArmState(_Result):
    tip: list[float]
    yaw_deg: float
    pitch_deg: float
    joints: list[float]
    gripper: float
    holding: bool


@dataclass(repr=False)
class State(_Result):
    """The step count and every arm's state, by arm name; ``state.<arm>`` is ``state.arms[arm]``."""

    step: int
    steps_left: int | None
    step_limit: int | None
    arms: dict[str, ArmState]

    def __getattr__(self, name: str) -> ArmState:
        arms = self.__dict__.get("arms") or {}
        if name in arms:
            return arms[name]  # type: ignore[no-any-return]
        raise AttributeError(f"{type(self).__name__} has no {name!r}; arms: {', '.join(arms)}")


@dataclass(repr=False)
class CameraInfo(_Result):
    name: str
    position: list[float]
    forward: list[float]
    focal_px: float
    size: list[int]


class RobotError(Exception):
    """Base of robot API failures; ``details`` holds numbers for the caller."""

    def __init__(self, message: str, details: dict[str, Any] | None = None) -> None:
        # ``details`` sits in ``args`` so it crosses RPC, which sends an exception's args.
        super().__init__(message, details or {})
        self.details = details or {}

    def __str__(self) -> str:
        return str(self.args[0])


class NotExecuted(RobotError):  # noqa: N818 - names the manual uses
    """Nothing moved: unreachable, unsafe, or over the step budget."""


class Blocked(RobotError):  # noqa: N818
    """The arm moved but stopped short (stalled, diverging, or short of the target)."""


class Dropped(RobotError):  # noqa: N818
    """The gripper lost the object it held."""


class NotFound(RobotError):  # noqa: N818
    """Perception found nothing matching the request."""


ERRORS: dict[str, type[RobotError]] = {
    cls.__name__: cls for cls in (RobotError, NotExecuted, Blocked, Dropped, NotFound)
}
