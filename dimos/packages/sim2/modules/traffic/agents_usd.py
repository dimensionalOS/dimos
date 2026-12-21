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

"""The USD of a crowd of traffic agents for a physics world: one anchor welded to the mount, and per agent a body on four servos off it (x, y and z prismatic, yaw revolute), starting where the agent starts. Its look is one of the scene's looks of its kind when the traffic map has some (inherited, so this USD names no file; a car painted through its body_color), else simple shapes: a person legs, a torso and a head, a car a body and a cabin, each a colour of its own."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import Protocol

import numpy as np

from dimos.packages.sim2.protocols.sim import PEOPLE_BIT
from dimos.packages.sim2.traffic.map import Walk

ROOT = "traffic_agents"
# a driving car's lamps (linear emission, above the look's bloom threshold): warm-white head, red tail
HEAD_LIGHT = (6.0, 5.6, 4.8)
TAIL_LIGHT = (4.0, 0.15, 0.1)
MASS = {"pedestrian": 70.0, "car": 300.0}
# Inertia about the up axis (kg m^2).
YAW_INERTIA = {"pedestrian": 1.4, "car": 100.0}
INERTIA = {"pedestrian": (18.0, 18.0, 1.4), "car": (60.0, 80.0, 100.0)}

SHIRTS = [
    (0.25, 0.45, 0.7),
    (0.7, 0.25, 0.25),
    (0.2, 0.55, 0.3),
    (0.85, 0.75, 0.3),
    (0.35, 0.35, 0.38),
    (0.9, 0.9, 0.88),
    (0.45, 0.25, 0.55),
]
PAINT = [
    (0.85, 0.85, 0.83),
    (0.1, 0.1, 0.12),
    (0.55, 0.57, 0.6),
    (0.6, 0.1, 0.1),
    (0.15, 0.25, 0.5),
    (0.3, 0.3, 0.32),
]


@dataclass(frozen=True)
class AgentBody:
    name: str
    kind: str  # "pedestrian" or "car"
    start: tuple[float, float, float]  # where it starts, in the mount's frame


def servo_names(name: str) -> tuple[str, str, str, str]:
    return (f"{name}_x", f"{name}_y", f"{name}_z", f"{name}_yaw")


def _shape(
    kind: str,
    name: str,
    translate: Sequence[float],
    color: Sequence[float],
    scale: Sequence[float] | None = None,
    **size: float,
) -> str:
    attrs = "".join(f"\n                double {k} = {v}" for k, v in size.items())
    ops = ['"xformOp:translate"'] + (['"xformOp:scale"'] if scale is not None else [])
    scale_line = (
        f"\n                float3 xformOp:scale = ({scale[0]}, {scale[1]}, {scale[2]})"
        if scale is not None
        else ""
    )
    return f'''
            def {kind} "{name}" (
                prepend apiSchemas = ["PhysicsCollisionAPI"]
            )
            {{
                # Touches nothing (rays and cameras still see it): the traffic runtime keeps it clear of everything.
                int mjc:conaffinity = 0
                int mjc:contype = 0
                color3f[] primvars:displayColor = [({color[0]}, {color[1]}, {color[2]})] (
                    interpolation = "constant"
                ){attrs}
                double3 xformOp:translate = ({translate[0]}, {translate[1]}, {translate[2]}){scale_line}
                uniform token[] xformOpOrder = [{", ".join(ops)}]
            }}
'''


def _person(color: Sequence[float]) -> str:
    legs = (0.18, 0.2, 0.28)
    return (
        _shape("Capsule", "left_leg", (0, 0.1, 0.46), legs, radius=0.08, height=0.72)
        + _shape("Capsule", "right_leg", (0, -0.1, 0.46), legs, radius=0.08, height=0.72)
        + _shape("Cube", "torso", (0, 0, 1.18), color, size=1, scale=(0.26, 0.45, 0.58))
        + _shape("Sphere", "head", (0, 0, 1.64), (0.87, 0.67, 0.53), radius=0.11)
    )


def _bumper() -> str:
    """What a robot bumps into of a person, whatever their look: a capsule as tall and wide as the simple person, touching robots only (PEOPLE_BIT) and drawn by no camera (group 3)."""
    return f"""
            def Capsule "bumper" (
                prepend apiSchemas = ["PhysicsCollisionAPI"]
            )
            {{
                int mjc:group = 3
                int mjc:contype = {PEOPLE_BIT}
                int mjc:conaffinity = 0
                double radius = 0.225
                double height = 1.3
                double3 xformOp:translate = (0, 0, 0.875)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
"""


def _car(color: Sequence[float]) -> str:
    return _shape("Cube", "body", (0, 0, 0.62), color, size=1, scale=(4.5, 1.8, 0.75)) + _shape(
        "Cube", "cabin", (-0.3, 0, 1.22), (0.15, 0.17, 0.2), size=1, scale=(2.4, 1.6, 0.5)
    )


def _look(path: str, color: Sequence[float] | None) -> str:
    """The scene's look class prim at ``path``, inherited so this USD names no file; a car painted ``color`` through its body_color, its head and tail lamps lit (head_light, tail_light: a parked car's placement leaves them dark)."""
    paint = (
        f"\n                color3f primvars:body_color = ({color[0]}, {color[1]}, {color[2]})"
        f"\n                color3f primvars:head_light = {HEAD_LIGHT}"
        f"\n                color3f primvars:tail_light = {TAIL_LIGHT}"
        if color is not None
        else ""
    )
    return f"""
            def Xform "look" (
                prepend inherits = <{path}>
            )
            {{{paint}
            }}
"""


def _part(path: str, pivot: Sequence[float]) -> str:
    """One rigid part of a walking look (``path``, in the model frame) in a body whose origin is its ``pivot``."""
    return f"""
            def Xform "look" (
                prepend inherits = <{path}>
            )
            {{
                double3 xformOp:translate = ({-pivot[0]}, {-pivot[1]}, {-pivot[2]})
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
"""


def walk_joint(name: str, part: str) -> str:
    """The hinge a walking agent's ``part`` swings on (set each tick from the look's walk cycle)."""
    return f"{name}_{part}"


class _Kinded(Protocol):
    @property
    def kind(self) -> str: ...


def dress(
    agents: Sequence[_Kinded], seed: int = 0, looks: Mapping[str, Sequence[str]] | None = None
) -> list[tuple[str | None, tuple[float, float, float]]]:
    """Each agent's look (a look prim path from ``looks``: kind -> paths, None for simple shapes) and colour, drawn from ``seed``."""
    rng = np.random.default_rng(seed)
    out: list[tuple[str | None, tuple[float, float, float]]] = []
    for agent in agents:
        choices = (looks or {}).get(agent.kind) or []
        look = choices[int(rng.integers(len(choices)))] if choices else None
        palette = PAINT if agent.kind == "car" else SHIRTS
        color = (
            palette[rng.integers(len(palette))]
            if look is None or agent.kind == "car"
            else (0.0, 0.0, 0.0)
        )
        out.append((look, color))
    return out


def _link(path: str, name: str, at: Sequence[float], mass: float) -> str:
    return f'''
        def Xform "{name}" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
        )
        {{
            float3 physics:diagonalInertia = (0.01, 0.01, 0.01)
            float physics:mass = {mass}
            double3 xformOp:translate = ({at[0]}, {at[1]}, {at[2]})
            uniform token[] xformOpOrder = ["xformOp:translate"]
{path}        }}
'''


def _joint(
    kind: str,
    name: str,
    axis: str,
    body0: str,
    body1: str,
    pos0: Sequence[float],
    damping: float,
    stiffness: float = 0.0,
) -> str:
    drive = "linear" if kind == "PhysicsPrismaticJoint" else "angular"
    return f'''
            def {kind} "{name}" (
                prepend apiSchemas = ["PhysicsDriveAPI:{drive}"]
            )
            {{
                float drive:{drive}:physics:damping = {damping}
                float drive:{drive}:physics:stiffness = {stiffness}
                float drive:{drive}:physics:targetPosition = 0
                uniform token physics:axis = "{axis}"
                rel physics:body0 = </{ROOT}/Geometry/{body0}>
                rel physics:body1 = </{ROOT}/Geometry/{body1}>
                point3f physics:localPos0 = ({pos0[0]}, {pos0[1]}, {pos0[2]})
                point3f physics:localPos1 = (0, 0, 0)
                quatf physics:localRot0 = (1, 0, 0, 0)
                quatf physics:localRot1 = (1, 0, 0, 0)
            }}
'''


def _actuator(name: str, joint_path: str, limit: float) -> str:
    return f'''
        def MjcActuator "{name}"
        {{
            custom token mjc:forceLimited = "true"
            custom double mjc:forceRange:max = {limit}
            custom double mjc:forceRange:min = {-limit}
            custom rel mjc:target = <{joint_path}>
        }}
'''


def gains(kind: str, rate_hz: float) -> tuple[float, float, float]:
    """(velocity damping, z stiffness, yaw damping) of an agent's servos: critically damped, with the control rate as bandwidth."""
    bandwidth = 2 * math.pi * rate_hz
    mass = MASS[kind] + 3.0
    return 2 * bandwidth * mass, bandwidth**2 * mass, 2 * bandwidth * YAW_INERTIA[kind]


def xy_force_limit(kind: str, rate_hz: float) -> float:
    """The force (N) an agent's x and y servos give at most: six times what its damping gives at 1 m/s."""
    return 6.0 * gains(kind, rate_hz)[0]


def agents_usd(
    agents: Sequence[AgentBody],
    rate_hz: float,
    seed: int = 0,
    looks: Mapping[str, Sequence[str]] | None = None,
    walks: Mapping[str, Walk] | None = None,
) -> str:
    """The USD of ``agents``' bodies, looks and colours drawn from ``seed``, a walking look's limbs each on a hinge."""
    links, actuators = [], []
    for agent, (look, color) in zip(agents, dress(agents, seed, looks), strict=True):
        x, y, z, yaw = servo_names(agent.name)
        damping, stiffness, yaw_damping = gains(agent.kind, rate_hz)
        mass = MASS[agent.kind]
        at = agent.start
        walk = (walks or {}).get(look) if look is not None and agent.kind == "pedestrian" else None
        limbs = []
        if walk is not None:
            shapes = _part(f"{look}/model/torso", (0, 0, 0))
            pivots = dict(zip(walk.parts, walk.pivots, strict=True))
            for part, parent, pivot in zip(walk.parts, walk.parents, walk.pivots, strict=True):
                parent_body, origin = (
                    (agent.name, np.zeros(3))
                    if parent == "torso"
                    else (f"{agent.name}_{parent}", pivots[parent])
                )
                hinge = _joint(
                    "PhysicsRevoluteJoint",
                    walk_joint(agent.name, part),
                    "Y",
                    parent_body,
                    f"{agent.name}_{part}",
                    pivot - origin,
                    0.0,
                )
                # its mass on the hinge, so gravity never swings it between ticks
                limbs.append(
                    _link(
                        hinge + _part(f"{look}/model/{part}", pivot),
                        f"{agent.name}_{part}",
                        np.array(at) + pivot,
                        0.5,
                    ).replace(
                        "float3 physics:diagonalInertia",
                        "point3f physics:centerOfMass = (0, 0, 0)\n            float3 physics:diagonalInertia",
                    )
                )
        elif look is not None:
            shapes = _look(look, color if agent.kind == "car" else None)
        else:
            shapes = _person(color) if agent.kind == "pedestrian" else _car(color)
        links.append(
            _link(
                _joint("PhysicsPrismaticJoint", x, "X", "anchor", f"{agent.name}_xl", at, damping),
                f"{agent.name}_xl",
                at,
                1.0,
            )
        )
        links.append(
            _link(
                _joint(
                    "PhysicsPrismaticJoint",
                    y,
                    "Y",
                    f"{agent.name}_xl",
                    f"{agent.name}_yl",
                    (0, 0, 0),
                    damping,
                ),
                f"{agent.name}_yl",
                at,
                1.0,
            )
        )
        links.append(
            _link(
                _joint(
                    "PhysicsPrismaticJoint",
                    z,
                    "Z",
                    f"{agent.name}_yl",
                    f"{agent.name}_zl",
                    (0, 0, 0),
                    damping,
                    stiffness,
                ),
                f"{agent.name}_zl",
                at,
                1.0,
            )
        )
        body = (
            _joint(
                "PhysicsRevoluteJoint",
                yaw,
                "Z",
                f"{agent.name}_zl",
                agent.name,
                (0, 0, 0),
                yaw_damping,
            )
            + shapes
            + (_bumper() if agent.kind == "pedestrian" else "")
        )
        links.append(
            _link(body, agent.name, at, mass).replace(
                "float3 physics:diagonalInertia = (0.01, 0.01, 0.01)",
                f"point3f physics:centerOfMass = (0, 0, 0.8)\n            float3 physics:diagonalInertia = {INERTIA[agent.kind]}",
            )
        )
        links += limbs
        geometry = f"/{ROOT}/Geometry"
        limit = xy_force_limit(agent.kind, rate_hz)
        actuators += [
            _actuator(x, f"{geometry}/{agent.name}_xl/{x}", limit),
            _actuator(y, f"{geometry}/{agent.name}_yl/{y}", limit),
            _actuator(z, f"{geometry}/{agent.name}_zl/{z}", 4.0 * mass * 9.81 + limit),
            _actuator(yaw, f"{geometry}/{agent.name}/{yaw}", 20.0 * yaw_damping),
        ]
    return f'''#usda 1.0
(
    defaultPrim = "{ROOT}"
    doc = "The traffic's agents ({sum(a.kind == "pedestrian" for a in agents)} people, {sum(a.kind == "car" for a in agents)} cars), generated by dimos sim2's TrafficSim: each a body on x, y, z and yaw servos off one anchor welded to its mount; they touch nothing but a robot (people, through a bumper), so the traffic runtime keeps them apart."
    kilogramsPerUnit = 1
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "{ROOT}" (
    kind = "component"
)
{{
    def Scope "Geometry"
    {{
        def Xform "anchor" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
        )
        {{
            float3 physics:diagonalInertia = (0.01, 0.01, 0.01)
            float physics:mass = 1
        }}
{"".join(links)}    }}

    def Scope "Physics"
    {{
{"".join(actuators)}    }}
}}
'''
