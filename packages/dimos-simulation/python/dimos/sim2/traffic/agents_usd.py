# Copyright 2026-2027 Dimensional Inc.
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

"""The USD of a crowd of traffic agents for a sim2 world, a kinematic robot (its bodies posed by commands, not moved by physics): per agent one body, and per limb of a walking look one more, each standing alone. Each body carries simple collider shapes that touch nothing (COLLISION_GROUP, so a collider-casting lidar sees them); its look is one of the scene's looks of its kind when the traffic map has some (inherited, so this USD names no file and a world without the looks, such as physics on a colliders-only scene, stays light), else the shapes are its look: a person legs, a torso and a head, a car a body and a cabin, each a colour of its own."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from dimos.sim2.traffic.constants import (
    BODY_CENTER_HEIGHT,
    CAR_BODY_CENTER,
    CAR_BODY_SIZE,
    CAR_CABIN_CENTER,
    CAR_CABIN_COLOR,
    CAR_CABIN_SIZE,
    HEAD_CENTER,
    HEAD_LIGHT,
    HEAD_RADIUS,
    INERTIA,
    LEG_APART,
    LEG_CENTER,
    LEG_COLOR,
    LEG_HEIGHT,
    LEG_RADIUS,
    LIMB_INERTIA,
    LIMB_MASS,
    MASS,
    PAINT,
    PROXY_CENTER,
    PROXY_COLOR,
    PROXY_HEIGHT,
    PROXY_RADIUS,
    SHIRTS,
    SKIN,
    TAIL_LIGHT,
    TORSO_CENTER,
    TORSO_SIZE,
)
from dimos.sim2.traffic.map import Walk
from dimos.simulation.sim_world.body import COLLISION_GROUP

ROOT = "traffic_agents"


@dataclass(frozen=True)
class AgentBody:
    name: str
    kind: str  # "pedestrian" or "car"
    start: tuple[float, float, float]  # where it starts, in the mount's frame


def limb_body(name: str, part: str) -> str:
    """The body of a walking agent's ``part``, posed each tick where the look's walk cycle swings it."""
    return f"{name}_{part}"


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
                prepend apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]
            )
            {{
                # Touches nothing (rays and cameras still see it): the traffic runtime keeps it clear of everything. MuJoCo's USD reader reads the group through MjcCollisionAPI.
                bool physics:collisionEnabled = 0
                uniform int mjc:group = {COLLISION_GROUP}
                color3f[] primvars:displayColor = [({color[0]}, {color[1]}, {color[2]})] (
                    interpolation = "constant"
                ){attrs}
                double3 xformOp:translate = ({translate[0]}, {translate[1]}, {translate[2]}){scale_line}
                uniform token[] xformOpOrder = [{", ".join(ops)}]
            }}
'''


def _person(color: Sequence[float]) -> str:
    legs = "".join(
        _shape(
            "Capsule",
            f"{side}_leg",
            (0, sign * LEG_APART, LEG_CENTER),
            LEG_COLOR,
            radius=LEG_RADIUS,
            height=LEG_HEIGHT,
        )
        for side, sign in (("left", 1), ("right", -1))
    )
    return (
        legs
        + _shape("Cube", "torso", (0, 0, TORSO_CENTER), color, size=1, scale=TORSO_SIZE)
        + _shape("Sphere", "head", (0, 0, HEAD_CENTER), SKIN, radius=HEAD_RADIUS)
    )


def _person_proxy() -> str:
    """What a lidar sees of a person with a look: one capsule as tall and wide as the simple person (a camera draws the look instead)."""
    return _shape(
        "Capsule",
        "proxy",
        (0, 0, PROXY_CENTER),
        PROXY_COLOR,
        radius=PROXY_RADIUS,
        height=PROXY_HEIGHT,
    )


def _car(color: Sequence[float]) -> str:
    return _shape("Cube", "body", CAR_BODY_CENTER, color, size=1, scale=CAR_BODY_SIZE) + _shape(
        "Cube", "cabin", CAR_CABIN_CENTER, CAR_CABIN_COLOR, size=1, scale=CAR_CABIN_SIZE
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


def _link(
    path: str,
    name: str,
    at: Sequence[float],
    mass: float,
    inertia: Sequence[float] = (LIMB_INERTIA, LIMB_INERTIA, LIMB_INERTIA),
    center: Sequence[float] = (0.0, 0.0, 0.0),
) -> str:
    return f'''
        def Xform "{name}" (
            prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
        )
        {{
            point3f physics:centerOfMass = ({center[0]}, {center[1]}, {center[2]})
            float3 physics:diagonalInertia = ({inertia[0]}, {inertia[1]}, {inertia[2]})
            float physics:mass = {mass}
            double3 xformOp:translate = ({at[0]}, {at[1]}, {at[2]})
            uniform token[] xformOpOrder = ["xformOp:translate"]
{path}        }}
'''


def agents_usd(
    agents: Sequence[AgentBody],
    seed: int = 0,
    looks: Mapping[str, Sequence[str]] | None = None,
    walks: Mapping[str, Walk] | None = None,
) -> str:
    """The USD of ``agents``' bodies, looks and colours drawn from ``seed``, a walking look's limbs each a body of its own at its pivot."""
    links = []
    for agent, (look, color) in zip(agents, dress(agents, seed, looks), strict=True):
        at = agent.start
        walk = (walks or {}).get(look) if look is not None and agent.kind == "pedestrian" else None
        if walk is not None:
            shapes = _part(f"{look}/model/torso", (0, 0, 0)) + _person_proxy()
            for part, pivot in zip(walk.parts, walk.pivots, strict=True):
                links.append(
                    _link(
                        _part(f"{look}/model/{part}", pivot),
                        limb_body(agent.name, part),
                        np.array(at) + pivot,
                        LIMB_MASS,
                    )
                )
        elif look is not None:
            shapes = _look(look, color if agent.kind == "car" else None) + (
                _car(color) if agent.kind == "car" else _person_proxy()
            )
        else:
            shapes = _person(color) if agent.kind == "pedestrian" else _car(color)
        links.append(
            _link(
                shapes,
                agent.name,
                at,
                MASS[agent.kind],
                INERTIA[agent.kind],
                (0.0, 0.0, BODY_CENTER_HEIGHT),
            )
        )
    people = sum(a.kind == "pedestrian" for a in agents)
    return f'''#usda 1.0
(
    defaultPrim = "{ROOT}"
    doc = "The traffic's agents ({people} people, {len(agents) - people} cars), generated by dimos sim2's TrafficSim: a kinematic robot, each body posed by the traffic runtime; they touch nothing, so the runtime keeps them apart."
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
{"".join(links)}    }}
}}
'''
