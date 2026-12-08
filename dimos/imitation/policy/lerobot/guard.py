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

"""Refuse a policy's action chunk that would take the tool somewhere unsafe.

The guard runs the arm's serial chain forward (plain NumPy, so it works in the
isolated policy runtime) on the current joints and on every action of a chunk,
and names the first problem: the first target too far from the tool's current
position, one step of the chunk moving the tool too far, or a target outside a
box in the chain's base frame. While a chunk runs, ``tracking_error`` measures
how far the tool has fallen off the chunk's planned path, e.g. when the arm is
blocked by an object or stopped by a fault.
"""

from __future__ import annotations

from collections.abc import Sequence
import xml.etree.ElementTree as ET

import numpy as np
from numpy.typing import ArrayLike, NDArray
from pydantic import Field, model_validator

from dimos.protocol.service.spec import BaseConfig

Vector3 = tuple[float, float, float]


class ChainLink(BaseConfig):
    """One URDF joint of a serial chain: its origin, and its axis if it turns."""

    xyz: Vector3 = (0.0, 0.0, 0.0)
    rpy: Vector3 = (0.0, 0.0, 0.0)
    joint: str | None = None  # a revolute joint's name; None for a fixed joint
    axis: Vector3 = (0.0, 0.0, 1.0)


class ChunkGuardConfig(BaseConfig):
    """Where the tool may go, checked on every chunk before it is executed."""

    chain: list[ChainLink] = Field(min_length=1)
    max_start_jump_m: float = Field(gt=0)
    max_step_m: float = Field(gt=0)
    workspace_min: Vector3
    workspace_max: Vector3
    # How far the measured tool may be from the running chunk's planned path;
    # None leaves the arm unwatched while a chunk runs.
    max_tracking_error_m: float | None = Field(default=None, gt=0)
    # How far behind the plan the arm may run (servo delay, speed cap) unflagged.
    tracking_lag_s: float = Field(default=0.3, ge=0)

    @model_validator(mode="after")
    def _box_and_joints(self) -> ChunkGuardConfig:
        if any(lo >= hi for lo, hi in zip(self.workspace_min, self.workspace_max, strict=True)):
            raise ValueError("workspace_min must be below workspace_max on every axis")
        if not self.joints:
            raise ValueError("the chain has no revolute joint")
        return self

    @property
    def joints(self) -> list[str]:
        return [link.joint for link in self.chain if link.joint is not None]


def serial_chain(urdf: str, joints: Sequence[str], tip_link: str) -> list[ChainLink]:
    """The URDF's chain from its root link to ``tip_link``, turning by ``joints`` in order."""
    by_child = {_link(joint, "child"): joint for joint in ET.fromstring(urdf).findall("joint")}
    path = []
    link = tip_link
    while link in by_child:
        joint = by_child[link]
        path.append(joint)
        link = _link(joint, "parent")
    if not path:
        raise ValueError(f"no joint leads to link {tip_link!r}")
    chain = []
    for joint in reversed(path):
        origin = joint.find("origin")
        axis = joint.find("axis")
        kind = joint.get("type")
        if kind not in ("fixed", "revolute", "continuous"):
            raise ValueError(f"joint {joint.get('name')!r} is {kind}; only revolute chains")
        chain.append(
            ChainLink(
                xyz=_vector(origin.get("xyz") if origin is not None else None),
                rpy=_vector(origin.get("rpy") if origin is not None else None),
                joint=None if kind == "fixed" else joint.get("name"),
                axis=_vector(axis.get("xyz") if axis is not None else "1 0 0"),
            )
        )
    found = [link.joint for link in chain if link.joint is not None]
    if found != list(joints):
        raise ValueError(f"the chain to {tip_link!r} turns by {found}, not {list(joints)}")
    return chain


def tool_positions(chain: Sequence[ChainLink], q: ArrayLike) -> NDArray[np.float64]:
    """Tool positions (..., 3) for joint values (..., n) in the chain's joint order."""
    values: NDArray[np.float64] = np.asarray(q, dtype=np.float64)
    flat = values.reshape(-1, values.shape[-1])
    pose: NDArray[np.float64] = np.broadcast_to(np.eye(4), (len(flat), 4, 4)).copy()
    column = 0
    for link in chain:
        pose = pose @ _origin(link)
        if link.joint is not None:
            pose = pose @ _turn(np.asarray(link.axis, dtype=np.float64), flat[:, column])
            column += 1
    if column != flat.shape[1]:
        raise ValueError(f"the chain has {column} joints; got {flat.shape[1]} values")
    return pose[:, :3, 3].reshape(*values.shape[:-1], 3)


def outside_workspace(config: ChunkGuardConfig, position: NDArray[np.floating]) -> bool:
    return bool(
        np.any(position < np.asarray(config.workspace_min))
        or np.any(position > np.asarray(config.workspace_max))
    )


def chunk_problem(
    config: ChunkGuardConfig,
    state: NDArray[np.floating],
    actions: NDArray[np.floating],
) -> str | None:
    """Why the tool must not follow ``actions`` (steps, n) from ``state`` (n,), or None."""
    now = tool_positions(config.chain, state)
    targets = tool_positions(config.chain, actions)
    jump = float(np.linalg.norm(targets[0] - now))
    if jump > config.max_start_jump_m:
        return (
            f"first target is {100 * jump:.1f} cm from the tool "
            f"(limit {100 * config.max_start_jump_m:.1f} cm)"
        )
    steps = np.linalg.norm(np.diff(targets, axis=0), axis=1)
    if len(steps) and float(steps.max()) > config.max_step_m:
        index = int(steps.argmax())
        return (
            f"step {index + 1} moves the tool {100 * float(steps[index]):.1f} cm "
            f"(limit {100 * config.max_step_m:.1f} cm)"
        )
    for index, target in enumerate(targets):
        if outside_workspace(config, target):
            where = ", ".join(f"{100 * v:.1f}" for v in target)
            return f"target {index} puts the tool at ({where}) cm, outside the workspace box"
    return None


def planned_path(
    config: ChunkGuardConfig,
    state: ArrayLike,
    actions: ArrayLike,
    step_s: float,
    sample_s: float = 0.01,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """Times (k,) and tool positions (k, 3) of a chunk run from ``state``.

    The arm goes linearly in joint space from ``state`` through each action, one
    action every ``step_s``, as the coordinator's trajectory task executes it.
    """
    joints = np.vstack([np.asarray(state, dtype=np.float64), np.asarray(actions, dtype=np.float64)])
    knots = np.arange(len(joints)) * step_s
    times = np.append(np.arange(0.0, knots[-1], sample_s), knots[-1])
    columns = [np.interp(times, knots, joints[:, j]) for j in range(joints.shape[1])]
    return times, tool_positions(config.chain, np.stack(columns, axis=1))


def tracking_error(
    config: ChunkGuardConfig,
    times: NDArray[np.float64],
    planned: NDArray[np.float64],
    elapsed: float,
    q: ArrayLike,
) -> float:
    """Distance from the tool at joints ``q`` to where the plan had it ``elapsed``
    seconds in, or up to ``tracking_lag_s`` earlier."""
    tool = tool_positions(config.chain, q)
    now = min(max(elapsed, 0.0), float(times[-1]))
    window = (times >= now - config.tracking_lag_s - 1e-9) & (times <= now + 1e-9)
    if not window.any():
        window[int(np.abs(times - now).argmin())] = True
    return float(np.linalg.norm(planned[window] - tool, axis=1).min())


def _link(joint: ET.Element, end: str) -> str:
    element = joint.find(end)
    name = None if element is None else element.get("link")
    if name is None:
        raise ValueError(f"joint {joint.get('name')!r} has no {end} link")
    return name


def _vector(text: str | None) -> Vector3:
    if not text:
        return (0.0, 0.0, 0.0)
    x, y, z = (float(v) for v in text.split())
    return (x, y, z)


def _origin(link: ChainLink) -> NDArray[np.float64]:
    roll, pitch, yaw = link.rpy
    cr, sr, cp, sp, cy, sy = (
        np.cos(roll),
        np.sin(roll),
        np.cos(pitch),
        np.sin(pitch),
        np.cos(yaw),
        np.sin(yaw),
    )
    transform = np.eye(4)
    # URDF rpy: rotate about x, then y, then z, all in the fixed frame.
    transform[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    transform[:3, 3] = link.xyz
    return transform


def _turn(axis: NDArray[np.float64], angles: NDArray[np.float64]) -> NDArray[np.float64]:
    """Rotations (n, 4, 4) by ``angles`` about the unit ``axis`` (Rodrigues)."""
    x, y, z = axis / np.linalg.norm(axis)
    c, s = np.cos(angles), np.sin(angles)
    t = 1.0 - c
    turn = np.zeros((len(angles), 4, 4))
    turn[:, 0, 0] = t * x * x + c
    turn[:, 0, 1] = t * x * y - s * z
    turn[:, 0, 2] = t * x * z + s * y
    turn[:, 1, 0] = t * x * y + s * z
    turn[:, 1, 1] = t * y * y + c
    turn[:, 1, 2] = t * y * z - s * x
    turn[:, 2, 0] = t * x * z - s * y
    turn[:, 2, 1] = t * y * z + s * x
    turn[:, 2, 2] = t * z * z + c
    turn[:, 3, 3] = 1.0
    return turn
