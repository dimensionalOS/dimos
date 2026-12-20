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

"""The USD of a crowd of traffic agents for a physics world: one anchor welded to the mount, and per agent a body on four servos off it (x, y and z prismatic, yaw revolute), starting where the agent starts. Its look is a library model of its kind when it is given some (a car one of the cars, painted through its body_color, a person one of the people), else simple shapes: a person legs, a torso and a head, a car a body and a cabin, each a colour of its own."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import functools

import numpy as np

ROOT = "traffic_agents"
# Velocity servo damping per kg (N s/m per kg): a body reaches a commanded speed in ~36 ms, as PedestrianSim's.
DAMPING_PER_KG = 28.0
# The z servo holds the ground height: stiff enough that gravity sags it under 1 cm.
Z_STIFFNESS_PER_KG = 1500.0
MASS = {"pedestrian": 70.0, "car": 300.0}
# Inertia about the up axis (kg m^2); the yaw servo's damping is 30 per unit, so it too settles in ~33 ms.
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
    kind: str, name: str, translate: Sequence[float], color: Sequence[float], **size: float
) -> str:
    attrs = "".join(f"\n                double {k} = {v}" for k, v in size.items() if k != "scale")
    scale = size.get("scale")
    ops = ['"xformOp:translate"'] + (['"xformOp:scale"'] if scale is not None else [])
    scale_line = (
        f"\n                float3 xformOp:scale = ({scale[0]}, {scale[1]}, {scale[2]})"
        if scale is not None
        else ""
    )  # type: ignore[index]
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
        + _shape("Cube", "torso", (0, 0, 1.18), color, size=1, scale=(0.26, 0.45, 0.58))  # type: ignore[arg-type]
        + _shape("Sphere", "head", (0, 0, 1.64), (0.87, 0.67, 0.53), radius=0.11)
    )


def _car(color: Sequence[float]) -> str:
    return (
        _shape("Cube", "body", (0, 0, 0.62), color, size=1, scale=(4.5, 1.8, 0.75))  # type: ignore[arg-type]
        + _shape("Cube", "cabin", (-0.3, 0, 1.22), (0.15, 0.17, 0.2), size=1, scale=(2.4, 1.6, 0.5))  # type: ignore[arg-type]
    )


@functools.cache
def _model_length(asset: str) -> float:
    """A library model's length along its x (its front)."""
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(asset)
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(
        stage.GetPseudoRoot()
    )
    return float(box.ComputeAlignedRange().GetSize()[0])


def _model(asset: str, length: float | None, color: Sequence[float] | None) -> str:
    """A library model (origin on the ground at its footprint's centre, facing +x), scaled uniformly to ``length`` along
    x (its own size when None), instanced, painted ``color`` through its body_color; it collides with nothing."""
    scale = 1.0 if length is None else round(length / max(_model_length(asset), 1e-6), 4)
    paint = (
        f"\n                color3f primvars:body_color = ({color[0]}, {color[1]}, {color[2]})"
        if color is not None
        else ""
    )
    return f"""
            def Xform "look" (
                instanceable = true
                prepend references = @{asset}@
            )
            {{
                float3 xformOp:scale = ({scale}, {scale}, {scale})
                uniform token[] xformOpOrder = ["xformOp:scale"]{paint}
            }}
"""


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


def gains(kind: str) -> tuple[float, float, float]:
    """(velocity damping, z stiffness, yaw damping) of an agent's servos."""
    mass = MASS[kind] + 3.0
    return DAMPING_PER_KG * mass, Z_STIFFNESS_PER_KG * mass, 30.0 * YAW_INERTIA[kind]


def agents_usd(
    agents: Sequence[AgentBody], seed: int = 0, models: dict[str, Sequence[str]] | None = None
) -> str:
    """The USD text of ``agents``' bodies, colours (and models, from ``models``: kind -> library model USDs) drawn from ``seed``."""
    rng = np.random.default_rng(seed)
    links, actuators = [], []
    for agent in agents:
        x, y, z, yaw = servo_names(agent.name)
        damping, stiffness, yaw_damping = gains(agent.kind)
        mass = MASS[agent.kind]
        at = agent.start
        choices = (models or {}).get(agent.kind) or []
        if choices:
            asset = choices[rng.integers(len(choices))]
            shapes = (
                _model(asset, 4.6, PAINT[rng.integers(len(PAINT))])
                if agent.kind == "car"
                else _model(asset, None, None)
            )
        else:
            shapes = (
                _person(SHIRTS[rng.integers(len(SHIRTS))])
                if agent.kind == "pedestrian"
                else _car(PAINT[rng.integers(len(PAINT))])
            )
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
        )
        links.append(
            _link(body, agent.name, at, mass).replace(
                "float3 physics:diagonalInertia = (0.01, 0.01, 0.01)",
                f"point3f physics:centerOfMass = (0, 0, 0.8)\n            float3 physics:diagonalInertia = {INERTIA[agent.kind]}",
            )
        )
        geometry = f"/{ROOT}/Geometry"
        limit = 6.0 * damping
        actuators += [
            _actuator(x, f"{geometry}/{agent.name}_xl/{x}", limit),
            _actuator(y, f"{geometry}/{agent.name}_yl/{y}", limit),
            _actuator(z, f"{geometry}/{agent.name}_zl/{z}", 4.0 * mass * 9.81 + limit),
            _actuator(yaw, f"{geometry}/{agent.name}/{yaw}", 20.0 * yaw_damping),
        ]
    return f'''#usda 1.0
(
    defaultPrim = "{ROOT}"
    doc = "The traffic's agents ({sum(a.kind == "pedestrian" for a in agents)} people, {sum(a.kind == "car" for a in agents)} cars), generated by dimos sim2's TrafficSim: each a body on x, y, z and yaw servos off one anchor welded to its mount; they touch nothing, so the traffic runtime keeps them apart."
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
