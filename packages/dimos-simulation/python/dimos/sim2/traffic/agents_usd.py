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

"""The USD of a crowd of traffic agents for a sim2 world: one anchor (welded to its mount) and per agent a body on four servos off it (x, y and z prismatic, yaw revolute), starting where the agent starts. Each body carries simple collider shapes that touch nothing (COLLISION_GROUP, so a collider-casting lidar sees them); its look is one of the scene's looks of its kind when the traffic map has some (inherited, so this USD names no file and a world without the looks, such as physics on a colliders-only scene, stays light), else the shapes are its look: a person legs, a torso and a head, a car a body and a cabin, each a colour of its own."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import Protocol

import numpy as np

from dimos.sim2.traffic.map import Walk
from dimos.simulation.sim_world.body import COLLISION_GROUP

ROOT = "traffic_agents"
# a driving car's lamps (linear emission, above the look's bloom threshold): warm-white head, red tail
HEAD_LIGHT = (6.0, 5.6, 4.8)
TAIL_LIGHT = (4.0, 0.15, 0.1)
MASS = {"pedestrian": 70.0, "car": 300.0}
INERTIA = {"pedestrian": (18.0, 18.0, 1.4), "car": (60.0, 80.0, 100.0)}
# Each servo slide's own link (x, y and z), which the body rides on.
SLIDE_MASS = 1.0
# A walking look's limb link, its mass on its hinge so gravity never swings it.
LIMB_MASS = 0.5
LIMB_INERTIA = 0.01
# The anchor's slide travel (m) either way: one 32-bit step, as MuJoCo refuses a joint range of zero.
HOLD_TRAVEL = float(np.finfo(np.float32).eps)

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


def walk_joint(name: str, part: str) -> str:
    """The hinge a walking agent's ``part`` swings on (driven each tick through the look's walk cycle)."""
    return f"{name}_{part}"


def servo_gains(inertia: float, rate_hz: float) -> tuple[float, float]:
    """(kp, kd) of a servo moving ``inertia`` (kg, or kg m^2 for a hinge): critically damped, with the control rate as bandwidth."""
    bandwidth = 2 * math.pi * rate_hz
    return bandwidth**2 * inertia, 2 * bandwidth * inertia


def carried_mass(kind: str) -> float:
    """What an agent's x and y servos move: its body and the slides under it."""
    return MASS[kind] + 3 * SLIDE_MASS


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
    legs = (0.18, 0.2, 0.28)
    return (
        _shape("Capsule", "left_leg", (0, 0.1, 0.46), legs, radius=0.08, height=0.72)
        + _shape("Capsule", "right_leg", (0, -0.1, 0.46), legs, radius=0.08, height=0.72)
        + _shape("Cube", "torso", (0, 0, 1.18), color, size=1, scale=(0.26, 0.45, 0.58))
        + _shape("Sphere", "head", (0, 0, 1.64), (0.87, 0.67, 0.53), radius=0.11)
    )


def _person_proxy() -> str:
    """What a lidar sees of a person with a look: one capsule as tall and wide as the simple person (a camera draws the look instead)."""
    return _shape("Capsule", "proxy", (0, 0, 0.875), (0.5, 0.5, 0.5), radius=0.225, height=1.3)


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
    inertia: Sequence[float] = (LIMB_INERTIA,) * 3,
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


def _joint(
    kind: str,
    name: str,
    axis: str,
    body0: str,
    body1: str,
    pos0: Sequence[float],
    gains: tuple[float, float],
) -> str:
    """A joint on a position servo (``gains``: stiffness, damping), holding where it starts until commanded."""
    drive = "linear" if kind == "PhysicsPrismaticJoint" else "angular"
    stiffness, damping = gains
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


def agents_usd(
    agents: Sequence[AgentBody],
    rate_hz: float,
    seed: int = 0,
    looks: Mapping[str, Sequence[str]] | None = None,
    walks: Mapping[str, Walk] | None = None,
) -> str:
    """The USD of ``agents``' bodies, looks and colours drawn from ``seed``, a walking look's limbs each on a hinge, every servo critically damped at ``rate_hz``."""
    links = []
    limb_gains = servo_gains(LIMB_INERTIA, rate_hz)
    for agent, (look, color) in zip(agents, dress(agents, seed, looks), strict=True):
        x, y, z, yaw = servo_names(agent.name)
        slide_gains = servo_gains(carried_mass(agent.kind), rate_hz)
        yaw_gains = servo_gains(INERTIA[agent.kind][2], rate_hz)
        at = agent.start
        walk = (walks or {}).get(look) if look is not None and agent.kind == "pedestrian" else None
        limbs = []
        if walk is not None:
            shapes = _part(f"{look}/model/torso", (0, 0, 0)) + _person_proxy()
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
                    limb_gains,
                )
                limbs.append(
                    _link(
                        hinge + _part(f"{look}/model/{part}", pivot),
                        f"{agent.name}_{part}",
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
        chain = (("anchor", x, "X", at), (f"{agent.name}_xl", y, "Y", (0, 0, 0)))
        for body0, joint, axis, pos0 in (*chain, (f"{agent.name}_yl", z, "Z", (0, 0, 0))):
            slide = f"{agent.name}_{joint.rpartition('_')[2]}l"
            links.append(
                _link(
                    _joint("PhysicsPrismaticJoint", joint, axis, body0, slide, pos0, slide_gains),
                    slide,
                    at,
                    SLIDE_MASS,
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
                yaw_gains,
            )
            + shapes
        )
        links.append(
            _link(body, agent.name, at, MASS[agent.kind], INERTIA[agent.kind], (0.0, 0.0, 0.8))
        )
        links += limbs
    people = sum(a.kind == "pedestrian" for a in agents)
    return f'''#usda 1.0
(
    defaultPrim = "{ROOT}"
    doc = "The traffic's agents ({people} people, {len(agents) - people} cars), generated by dimos sim2's TrafficSim: each a body on x, y, z and yaw position servos off one anchor welded to its mount; they touch nothing, so the traffic runtime keeps them apart."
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
            float3 physics:diagonalInertia = ({LIMB_INERTIA}, {LIMB_INERTIA}, {LIMB_INERTIA})
            # As heavy as all it carries: the z servos' damping (which MuJoCo steps explicitly) pulls on it through its slide, and on a light anchor that diverged.
            float physics:mass = {max(SLIDE_MASS, sum(carried_mass(a.kind) for a in agents))}

            # Held still off the world by a slide with no travel to speak of (its limits are a constraint, solved implicitly, so the servos' pull on it never grows): a mounted part jointed to nothing is set free of its mount, and the servos' pull would fling a free anchor.
            def PhysicsPrismaticJoint "hold"
            {{
                uniform token physics:axis = "Z"
                rel physics:body1 = </{ROOT}/Geometry/anchor>
                float physics:lowerLimit = {-HOLD_TRAVEL}
                float physics:upperLimit = {HOLD_TRAVEL}
            }}
        }}
{"".join(links)}    }}
}}
'''
