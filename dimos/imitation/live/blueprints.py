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

"""Runnable dimOS blueprints for Live Imitation (generic factory + lazy robot stacks)."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import importlib
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.module import ModuleBase
from dimos.imitation.live.module import LiveImitationModule
from dimos.imitation.live.wire import DEFAULT_LEARNER_PORT

if TYPE_CHECKING:
    from dimos.imitation.live.a1z_blueprint import (
        A1Z_JOINTS as A1Z_JOINTS,
        A1Z_LIVE_ACCEL_LIMITS as A1Z_LIVE_ACCEL_LIMITS,
        A1Z_LIVE_MAX_STEP as A1Z_LIVE_MAX_STEP,
        _a1z_actor_and_cameras as _a1z_actor_and_cameras,
        live_imitation_a1z as live_imitation_a1z,
    )
    from dimos.imitation.live.piper_blueprint import (
        PIPER_LIVE_ACCEL_LIMITS as PIPER_LIVE_ACCEL_LIMITS,
        PIPER_LIVE_BOUNDS as PIPER_LIVE_BOUNDS,
        PIPER_LIVE_MAX_STEP as PIPER_LIVE_MAX_STEP,
        _piper_actor_and_cameras as _piper_actor_and_cameras,
        live_imitation_piper as live_imitation_piper,
    )

_LAZY_EXPORTS: dict[str, str] = {
    "PIPER_LIVE_MAX_STEP": "dimos.imitation.live.piper_blueprint",
    "PIPER_LIVE_ACCEL_LIMITS": "dimos.imitation.live.piper_blueprint",
    "PIPER_LIVE_BOUNDS": "dimos.imitation.live.piper_blueprint",
    "_piper_actor_and_cameras": "dimos.imitation.live.piper_blueprint",
    "live_imitation_piper": "dimos.imitation.live.piper_blueprint",
    "A1Z_JOINTS": "dimos.imitation.live.a1z_blueprint",
    "A1Z_LIVE_MAX_STEP": "dimos.imitation.live.a1z_blueprint",
    "A1Z_LIVE_ACCEL_LIMITS": "dimos.imitation.live.a1z_blueprint",
    "_a1z_actor_and_cameras": "dimos.imitation.live.a1z_blueprint",
    "live_imitation_a1z": "dimos.imitation.live.a1z_blueprint",
}


def build_live_imitation_blueprint(
    arm_stack: MetaBlueprint,
    *,
    joint_names: Sequence[str],
    cameras: Sequence[str] = ("external",),
    camera_modules: MetaBlueprint | None = None,
    learner_address: str = f"127.0.0.1:{DEFAULT_LEARNER_PORT}",
    bounds: Sequence[tuple[float, float]] | None = None,
    max_step: Sequence[float] | None = None,
    accel_limits: Sequence[float] | None = None,
    extra_remaps: Sequence[tuple[type[ModuleBase] | str, str, str]] = (),
) -> MetaBlueprint:
    """Compose :class:`LiveImitationModule` onto any arm coordinator stack and camera choice."""
    actor = LiveImitationModule.blueprint(
        instance_name="LiveImitation",
        joint_names=list(joint_names),
        cameras=list(cameras),
        learner_address=learner_address,
        bounds=list(bounds) if bounds is not None else None,
        max_step=list(max_step) if max_step is not None else None,
        accel_limits=list(accel_limits) if accel_limits is not None else None,
    )
    parts: list[Blueprint | MetaBlueprint] = [arm_stack, actor]
    if camera_modules is not None:
        parts.append(camera_modules)
    bp = autoconnect(*parts)
    return bp.remappings(list(extra_remaps)) if extra_remaps else bp


def _build_actor_camera_choice(
    *,
    joint_names: Sequence[str],
    bounds: Sequence[tuple[float, float]] | None,
    max_step: Sequence[float] | None,
    accel_limits: Sequence[float] | None,
    camera_choices: Mapping[str, tuple[Sequence[str], Blueprint | MetaBlueprint]],
    default: str,
) -> MetaBlueprint:
    """Pair each camera choice with a matching ``LiveImitationModule(cameras=...)``."""
    choices: dict[str, Blueprint | MetaBlueprint] = {}
    for choice_name, (cam_names, cam_bp) in camera_choices.items():
        actor = LiveImitationModule.blueprint(
            instance_name="LiveImitation",
            joint_names=list(joint_names),
            cameras=list(cam_names),
            bounds=list(bounds) if bounds is not None else None,
            max_step=list(max_step) if max_step is not None else None,
            accel_limits=list(accel_limits) if accel_limits is not None else None,
        )
        choices[choice_name] = autoconnect(actor, cam_bp)
    return autoconnect(ChoiceAtom(name="camera", default=default, choices=choices))


def __getattr__(name: str) -> Any:
    target_module = _LAZY_EXPORTS.get(name)
    if target_module is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    loaded = importlib.import_module(target_module)
    value = getattr(loaded, name)
    globals()[name] = value
    return value
