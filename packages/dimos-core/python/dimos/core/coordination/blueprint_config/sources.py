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

"""Configuration sources: config file, environment, and GlobalConfig resolution."""

from __future__ import annotations

from collections.abc import Mapping
import json
import os
from pathlib import Path
from typing import Any

from dotenv import dotenv_values
from pydantic import AliasChoices, ValidationError

from dimos.core.coordination.blueprint_config.errors import (
    BlueprintConfigError,
    format_validation_error,
)
from dimos.core.coordination.blueprint_config.fields import leaf_fields, scalar_annotation_types
from dimos.core.coordination.blueprint_config.schema import (
    OptionTarget,
    coerce_cli_value,
    coerce_environment_value,
    normalize_option_name,
)
from dimos.core.coordination.blueprint_config.values import deep_set, plain_mapping
from dimos.core.global_config import ENV_FILE, GlobalConfig, dotenv_files
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def global_schema_defaults() -> dict[str, Any]:
    """Return GlobalConfig defaults without consulting environment sources."""
    defaults = GlobalConfig.model_construct().model_dump(mode="python")
    return plain_mapping(defaults)


# Environment names of former GlobalConfig fields and where each setting lives
# now. A leftover one would otherwise configure nothing, silently.
REMOVED_ENVIRONMENT_NAMES: dict[str, str] = {
    "UNITREE_AES_128_KEY": "GO2CONNECTION__AES_128_KEY (or the G1 connection's AES_128_KEY)",
    "XARM7_IP": "XARMCONNECTION__IP",
    "XARM6_IP": "XARMCONNECTION__IP",
    "LITE6_IP": "XARMCONNECTION__IP",
    "CAN_PORT": "PIPERCONNECTION__CAN_PORT (or the arm connection's CAN_PORT)",
    "DEVICE_PATH": "A750CONNECTION__DEVICE_PATH",
    "REPLAY_EXIT": "GO2CONNECTION__REPLAY_EXIT",
    "OBSTACLE_AVOIDANCE": "GO2CONNECTION__OBSTACLE_AVOIDANCE",
    "NEW_MEMORY": "TEMPORALMEMORY__NEW_MEMORY",
    "DETECTION_MODEL": "PERCEIVELOOPSKILL__DETECTION_MODEL",
    "NERF_SPEED": "REPLANNINGASTARPLANNER__NERF_SPEED",
    "RERUN_OPEN": "RERUNBRIDGEMODULE__RERUN_OPEN",
    "RERUN_WEB": "RERUNBRIDGEMODULE__RERUN_WEB",
    "RERUN_SAVE": "RERUNBRIDGEMODULE__RERUN_SAVE",
    "RERUN_HOST": "RERUNBRIDGEMODULE__HOST and RERUNWEBSOCKETSERVER__HOST",
    "RERUN_WEBSOCKET_SERVER_PORT": "RERUNWEBSOCKETSERVER__PORT",
    "MUJOCO_CAMERA_POSITION": "GO2CONNECTION__MUJOCO__CAMERA_POSITION",
    "MUJOCO_ROOM": "GO2CONNECTION__MUJOCO__ROOM",
    "MUJOCO_ROOM_FROM_OCCUPANCY": "GO2CONNECTION__MUJOCO__ROOM_FROM_OCCUPANCY",
    "MUJOCO_START_POS": "GO2CONNECTION__MUJOCO__START_POS",
    "MUJOCO_STEPS_PER_FRAME": "GO2CONNECTION__MUJOCO__STEPS_PER_FRAME",
    "MUJOCO_SHADOWS": "GO2CONNECTION__MUJOCO__SHADOWS",
    "MUJOCO_GLOBAL_COSTMAP_FROM_OCCUPANCY": "MAP__GLOBAL_COSTMAP_FROM_OCCUPANCY",
    "MUJOCO_GLOBAL_MAP_FROM_POINTCLOUD": "MAP__GLOBAL_MAP_FROM_POINTCLOUD",
    "MUJOCO_SCENE": "MUJOCOSIMMODULE__ADDRESS",
    "DIMSIM_SCENE": "GO2CONNECTION__DIMSIM__SCENE",
    "DIMSIM_PORT": "GO2CONNECTION__DIMSIM__PORT",
    "DIMSIM_HEADLESS": "GO2CONNECTION__DIMSIM__HEADLESS",
    "DIMSIM_READY_TIMEOUT": "GO2CONNECTION__DIMSIM__READY_TIMEOUT",
    "MCP_PORT": "MCPSERVER__PORT",
    "ROBOT_ID": "RELAYBRIDGEMODULE__ROBOT_ID",
    "RELAY_CA": "RELAYBRIDGEMODULE__RELAY_CA",
    "RELAY_KEY": "RELAYBRIDGEMODULE__RELAY_KEY",
    "TYPESAFE_API_KEY": "TYPESAFENAVIGATIONAGENT__API_KEY",
    "DIMOS_API_KEY": "DIMOS_CLOUD_API_KEY",
    "DIMOS_HTTP_TIMEOUT": "DIMOS_CLOUD_HTTP_TIMEOUT",
    "DIMOS_UPLOAD_CODEC": "DIMOS_CLOUD_UPLOAD_CODEC",
    "DIMOS_UPLOAD_RETRIES": "DIMOS_CLOUD_UPLOAD_RETRIES",
    "DIMOS_UPLOAD_CHUNK_MB": "DIMOS_CLOUD_UPLOAD_CHUNK_MB",
    "DIMOS_UPLOAD_QUIET_S": "DIMOS_CLOUD_UPLOAD_QUIET_S",
    "DIMOS_STAGING_DIR": "DIMOS_CLOUD_STAGING_DIR",
}

# Ignoring these can select the wrong hardware or lose credentials. Other
# obsolete names may belong to unrelated tools sharing the same environment.
REQUIRED_ENVIRONMENT_MIGRATIONS = frozenset(
    {
        "UNITREE_AES_128_KEY",
        "XARM7_IP",
        "XARM6_IP",
        "LITE6_IP",
        "CAN_PORT",
        "DEVICE_PATH",
        "RELAY_KEY",
        "TYPESAFE_API_KEY",
        "DIMOS_API_KEY",
    }
)


def configuration_environment(
    environ: Mapping[str, str] | None,
) -> Mapping[str, str]:
    if environ is None:
        if ENV_FILE is None:
            environ = os.environ
        else:
            from_dotenv: dict[str, str] = {}
            for dotenv_path in dotenv_files(ENV_FILE):
                for key, value in dotenv_values(dotenv_path).items():
                    if value is not None:
                        from_dotenv[key] = value
            environ = {**from_dotenv, **os.environ}
    removed = sorted(name for name in environ if name.upper() in REMOVED_ENVIRONMENT_NAMES)
    required = [name for name in removed if name.upper() in REQUIRED_ENVIRONMENT_MIGRATIONS]
    if required:
        hints = "; ".join(
            f"{name} -> {REMOVED_ENVIRONMENT_NAMES[name.upper()]}" for name in required
        )
        raise BlueprintConfigError(
            f"Environment variable(s) of removed global settings: {hints}. "
            "Remove the old names and configure their replacements "
            "(see packages/dimos-core/docs/usage/configuration.md)."
        )
    if removed:
        logger.warning(
            "Ignoring environment variables of removed global settings; "
            "use their replacements (see packages/dimos-core/docs/usage/configuration.md)",
            replacements={name: REMOVED_ENVIRONMENT_NAMES[name.upper()] for name in removed},
        )
    return environ


def validate_global_values(values: Mapping[str, Any]) -> dict[str, Any]:
    known = global_environment_names()
    unknown = sorted(key for key in values if key.lower() not in known)
    if unknown:
        raise BlueprintConfigError(
            "Unknown global configuration field(s): "
            + ", ".join(unknown)
            + ". Module settings belong in the owning module's configuration section."
        )
    try:
        model = GlobalConfig.model_validate(values)
    except ValidationError as error:
        raise BlueprintConfigError(format_validation_error("g", error)) from error
    return model.model_dump(mode="python")


def read_config_file(path: Path, *, missing_ok: bool = False) -> Mapping[str, Any]:
    try:
        raw = path.read_bytes()
    except OSError as error:
        if missing_ok and isinstance(error, FileNotFoundError):
            return {}
        raise BlueprintConfigError(f"Could not read config file {path}: {error}") from error
    try:
        # json.loads(bytes) uses surrogatepass and skips universal newlines.
        text = raw.decode(json.detect_encoding(raw)).replace("\r\n", "\n").replace("\r", "\n")
        values = json.loads(text)
    except UnicodeDecodeError as error:
        raise BlueprintConfigError(
            f"Invalid JSON encoding in config file {path}: {error}"
        ) from error
    except json.JSONDecodeError as error:
        raise BlueprintConfigError(
            f"Invalid JSON in config file {path}: {error.msg} "
            f"(line {error.lineno}, column {error.colno})"
        ) from error
    if not isinstance(values, Mapping):
        raise BlueprintConfigError(f"Config file {path} must contain a JSON object.")
    return values


def merge_global_environment(
    destination: dict[str, Any],
    environ: Mapping[str, str],
) -> None:
    global_env_priority = global_environment_priority()
    targets = _global_option_targets()
    applied_rank: dict[str, int] = {}

    def set_coerced(path: tuple[str, ...], raw_name: str, value: str) -> None:
        target = targets.get(normalize_option_name(".".join(path)))
        coerced = value if target is None else coerce_environment_value(value, target, raw_name)
        deep_set(destination, path, coerced)

    for raw_name, value in environ.items():
        entry = global_env_priority.get(raw_name.lower())
        if entry is not None:
            global_field, rank = entry
            if global_field not in applied_rank or rank < applied_rank[global_field]:
                set_coerced((global_field,), raw_name, value)
                applied_rank[global_field] = rank
            continue
        parts = tuple(part.lower().replace("-", "_") for part in raw_name.split("__"))
        if len(parts) >= 2 and parts[0] == "g":
            if len(parts) == 2 and (alias_entry := global_env_priority.get(parts[1])) is not None:
                global_field, rank = alias_entry
                if global_field not in applied_rank or rank < applied_rank[global_field]:
                    set_coerced((global_field,), raw_name, value)
                    applied_rank[global_field] = rank
            else:
                set_coerced(parts[1:], raw_name, value)


def _global_option_targets() -> dict[str, OptionTarget]:
    targets: dict[str, OptionTarget] = {}
    for path, annotation in leaf_fields(GlobalConfig):
        target = OptionTarget(
            section="global",
            root="g",
            path=path,
            annotations=(annotation,),
        )
        targets[normalize_option_name(target.relative_name)] = target
        targets[normalize_option_name(target.qualified_name)] = target
        if len(path) == 1:
            for alias in global_cli_aliases(path[0]):
                targets[normalize_option_name(alias)] = target
                targets[normalize_option_name(f"g.{alias}")] = target
    return targets


def merge_global_cli(
    destination: dict[str, Any],
    tokens: tuple[str, ...],
) -> None:
    targets = _global_option_targets()
    index = 0
    while index < len(tokens):
        token = tokens[index]
        if not token.startswith("--"):
            index += 1
            continue

        option, separator, attached_value = token[2:].partition("=")
        normalized = normalize_option_name(option)
        target = targets.get(normalized)
        negated = False
        if target is None and normalized.startswith("no_"):
            target = targets.get(normalized.removeprefix("no_"))
            negated = target is not None and target.is_bool
        if target is None:
            index += 1
            continue

        if separator:
            raw_value: Any = attached_value
        elif negated:
            raw_value = False
        elif target.is_bool:
            if index + 1 < len(tokens) and not tokens[index + 1].startswith("--"):
                index += 1
                raw_value = tokens[index]
            else:
                raw_value = True
        else:
            if index + 1 >= len(tokens) or tokens[index + 1].startswith("--"):
                raise BlueprintConfigError(
                    f"Option --{option} requires a value. "
                    f"Use --{option}=VALUE when the value starts with '--'."
                )
            index += 1
            raw_value = tokens[index]

        if negated and separator:
            raise BlueprintConfigError(f"Negated option --{option} does not accept a value.")
        deep_set(destination, target.path, coerce_cli_value(raw_value, target, option))
        index += 1


def global_cli_aliases(field_name: str) -> tuple[str, ...]:
    """Lowercase alternate CLI names declared via AliasChoices (e.g. ``zenoh_domain``)."""
    info = GlobalConfig.model_fields.get(field_name)
    if info is None or not isinstance(info.validation_alias, AliasChoices):
        return ()
    return tuple(
        choice
        for choice in info.validation_alias.choices
        if isinstance(choice, str) and choice.islower() and choice != field_name
    )


def reserved_global_short_names() -> set[str]:
    reserved = set(GlobalConfig.model_fields)
    for name, info in GlobalConfig.model_fields.items():
        reserved.update(global_cli_aliases(name))
        if scalar_annotation_types(info.annotation) == {bool}:
            reserved.add(f"no_{name}")
    return reserved


def global_environment_priority() -> dict[str, tuple[str, int]]:
    """Map lowercase env/alias name to ``(canonical_field_name, priority_rank)``.

    Lower rank wins, matching ``AliasChoices`` order (so ``DIMOS_DOMAIN_ID``
    takes precedence over ``ZENOH_DOMAIN``, and ``DIMOS_TRANSPORT`` over ``TRANSPORT``).
    """
    priorities: dict[str, tuple[str, int]] = {}
    for field_name, info in GlobalConfig.model_fields.items():
        rank = 0
        alias = info.validation_alias
        if isinstance(alias, str):
            priorities.setdefault(alias.lower(), (field_name, rank))
            rank += 1
        elif isinstance(alias, AliasChoices):
            for choice in alias.choices:
                if isinstance(choice, str):
                    priorities.setdefault(choice.lower(), (field_name, rank))
                    rank += 1
        priorities.setdefault(field_name.lower(), (field_name, rank))
    return priorities


def global_environment_names() -> dict[str, str]:
    return {name: field for name, (field, _) in global_environment_priority().items()}


def canonicalize_global_mapping(values: Mapping[str, Any]) -> dict[str, Any]:
    """Translate known GlobalConfig alias keys (e.g. ``zenoh_domain`` -> ``domain_id``).

    Unknown keys are preserved untouched so validation reports them clearly.
    When both a canonical name and an alias appear, ``AliasChoices`` priority wins.
    """
    priorities = global_environment_priority()
    result: dict[str, Any] = {}
    best_rank: dict[str, int] = {}
    for key, value in values.items():
        entry = priorities.get(key.lower())
        if entry is None:
            result[key] = value
            continue
        canonical, rank = entry
        if canonical not in best_rank or rank < best_rank[canonical]:
            result[canonical] = value
            best_rank[canonical] = rank
    return result
