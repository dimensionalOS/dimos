# Copyright 2025-2026 Dimensional Inc.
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

"""Stack composition, process management, and shared transport settings.

Module and subsystem settings belong to their owners' configuration classes.
"""

from collections.abc import Mapping
import os
from pathlib import Path
from threading import RLock
from typing import TYPE_CHECKING, Any, Literal, TypeAlias, TypeVar, get_args

from pydantic import AliasChoices, Field
from pydantic_settings import (
    BaseSettings,
    DotEnvSettingsSource,
    EnvSettingsSource,
    PydanticBaseSettingsSource,
    SettingsConfigDict,
)

from dimos.constants import DEFAULT_BUILD_NATIVE
from dimos.core.domain_id import (
    DOMAIN_ENV_ALIASES,
    DOMAIN_ID_PATTERN,
    default_domain_id,
    domain_env_alias,
    workspace_dotenv_paths,
)
from dimos.visualization.rerun.constants import ViewerBackend, viewer_installed

TransportBackend: TypeAlias = Literal["lcm", "zenoh"]
# How one zenoh session joins the network.
ZenohMode: TypeAlias = Literal["peer", "client", "router"]
# How every session in every process joins it. A router binds a port only one
# process can hold, so it is pinned on the one session that owns that port.
ZenohProcessMode: TypeAlias = Literal["peer", "client"]

# Backward-compatible alias for DOMAIN_ID_PATTERN.
ZENOH_DOMAIN_PATTERN = DOMAIN_ID_PATTERN

# pytest exports PYTEST_VERSION to the whole process tree. Tests must not pick up
# a developer's .env (ROBOT_IP, SIMULATION, ...); conftest.py exports the
# LLM API keys itself.
ENV_FILE = None if "PYTEST_VERSION" in os.environ else ".env"


def dotenv_files(env_file: str | None = ENV_FILE) -> tuple[Path, ...]:
    """Resolve ``.env`` files in low-to-high precedence (workspace root, then cwd)."""
    if env_file is None:
        return ()
    env_path = Path(env_file)
    if env_path.is_absolute():
        return (env_path,)
    return workspace_dotenv_paths(filename=env_path.name)


# Only the shared instance defers reading the environment.
_pending_config: "GlobalConfig | None" = None


class GlobalConfig(BaseSettings):
    robot_ip: str | None = None
    robot_ips: str | None = None
    simulation: str = ""
    replay: bool = False
    replay_db: str = "8a19846a0adf5755815fd039492c0255/go2_short"
    record: Literal["", "sqlite", "mcap"] = ""
    record_topics: str = "*"  # comma-separated globs on the topic slug (/a/b -> a_b)
    # How every zenoh session this process opens joins the network.
    zenoh_mode: ZenohProcessMode = "peer"
    # Extra locators every session dials, alongside those derived from --robot-ip.
    # Comma-separated, e.g. tcp/127.0.0.1:7447. Names a router or any non-robot peer.
    zenoh_connect: str = ""
    # Discover zenoh peers across the network.
    # Toggling off drops back to loopback-only discovery:
    # Sibling worker processes still find each other,
    # remote peers come solely from the connect endpoints derived from --robot-ip
    zenoh_scouting: bool = False
    # Interface multicast scouting binds to, e.g. wlan0.
    # Empty derives it from zenoh_scouting.
    zenoh_interface: str = ""
    # Whether multicast scouting runs at all. zenoh_scouting only sets its reach.
    zenoh_multicast: bool = True
    # Multicast group scouting joins, e.g. 224.0.0.224:7446. Empty takes zenoh's
    # own. Moving it walks a session onto a private discovery bus, which is how
    # parallel sessions on one machine stay apart (LCM_DEFAULT_URL's analog).
    zenoh_scout_addr: str = ""
    # Whether peers propagate the peers they already know over established links.
    # Unlike multicast scouting this reaches nothing new on the LAN, and zenoh
    # needs it to resolve the key expressions a linked peer sends.
    zenoh_gossip: bool | None = True
    # Seconds ZenohService.start() blocks for the configured connect endpoints to
    # link before giving up and continuing. 0 disables the wait.
    zenoh_connect_timeout: float = Field(default=1.0, ge=0, le=86400)
    # Turn off when the locked-memory limit is low: shared memory then silently drops large messages.
    zenoh_shm: bool = True
    # Off: share a zenoh bus with a stack that already owns the Coordinator name.
    serve_coordinator_rpc: bool = True
    # Transport-agnostic domain identifier isolating streams and RPCs across
    # Zenoh (`dimos-domains/<id>/`), LCM (hashed multicast port bucket), and
    # DDS (integer domain 0..101). Auto-generated deterministically from
    # `(machine_id, workspace_dir)` when unset; set to `""` to use the unscoped
    # default namespace. A hosted run pins its run id.
    domain_id: str = Field(
        default_factory=default_domain_id,
        pattern=DOMAIN_ID_PATTERN,
        validation_alias=AliasChoices(*DOMAIN_ENV_ALIASES),
        description=(
            "Isolate streams and RPCs across transports (Zenoh key prefix, LCM port bucket, "
            "DDS domain 0..101). Auto-generated per machine and directory when unset; "
            "set to '' for the unscoped default namespace."
        ),
    )
    # rerun comes with dimos-visualization. Without it there is no viewer.
    viewer: ViewerBackend = "rerun" if viewer_installed() else "none"
    n_workers: int = 2
    scene_package: str | None = None
    robot_model: str | None = None
    # Robot geometry shared by every navigation and patrol module in a stack;
    # a module config may still override it for itself.
    robot_width: float = 0.3
    robot_rotation_diameter: float = 0.6
    # `DIMOS_TRANSPORT` (or `.env`) is the single switch read by every process
    # (dimos, humancli, agentspy, dtop). The `transport` alias keeps the bare
    # env name and the `--transport` CLI flag (which sets the field by name) working.
    transport: TransportBackend = Field(
        default="zenoh",
        validation_alias=AliasChoices("DIMOS_TRANSPORT", "transport"),
    )
    build_native: bool = DEFAULT_BUILD_NATIVE
    dtop: bool = Field(default=False, description="Publish live resource stats for dtop.")
    listen_host: str = "127.0.0.1"
    local_relay: bool = False
    topic_metadata: bool = False
    """Publish bounded Zenoh stream descriptors for a trusted topic service."""
    relay_url: str | None = None
    """HTTP URL of a relay started elsewhere (e.g. http://localhost:7780); the
    bridge discovers its WebTransport endpoint through /api/info."""

    model_config = SettingsConfigDict(
        env_file_encoding="utf-8",
        env_parse_none_str="null",
        extra="ignore",
        validate_assignment=True,
    )

    def __init__(self, **values: Any) -> None:
        if "_env_file" not in values:
            values["_env_file"] = dotenv_files(ENV_FILE) or None
        super().__init__(**values)

    @classmethod
    def settings_customise_sources(
        cls,
        settings_cls: type[BaseSettings],
        init_settings: PydanticBaseSettingsSource,
        env_settings: PydanticBaseSettingsSource,
        dotenv_settings: PydanticBaseSettingsSource,
        file_secret_settings: PydanticBaseSettingsSource,
    ) -> tuple[PydanticBaseSettingsSource, ...]:
        for source in (env_settings, dotenv_settings):
            if not isinstance(source, EnvSettingsSource):
                continue
            normalized = _environment_values(source.env_vars)
            # Pydantic combines files by spelling. Only collisions need another
            # look at the later files to tell which one supplied the winning alias.
            if (
                isinstance(source, DotEnvSettingsSource)
                and isinstance(source.env_file, (tuple, list))
                and len(normalized) < len(source.env_vars)
            ):
                for path in source.env_file[1:]:
                    layer = DotEnvSettingsSource(
                        settings_cls,
                        env_file=path,
                        env_file_encoding=source.env_file_encoding,
                        env_ignore_empty=source.env_ignore_empty,
                        env_parse_none_str=source.env_parse_none_str,
                    )
                    normalized.update(_environment_values(layer.env_vars))
            # Pydantic tags null tokens before alias resolution. Keep literal text
            # for non-nullable fields, e.g. a domain named "null".
            for name, info in settings_cls.model_fields.items():
                value = normalized.get(name)
                if value == "null" and type(None) not in get_args(info.annotation):
                    normalized[name] = str(value)
            source.env_vars = normalized
        return (init_settings, env_settings, dotenv_settings, file_secret_settings)

    # Exposing these hooks to mypy would allow reads and writes of unknown fields.
    if not TYPE_CHECKING:

        def __getattribute__(self, name: str) -> Any:
            if self is _pending_config and name != "update":
                get_global_config()
            return super().__getattribute__(name)

        def __setattr__(self, name: str, value: Any) -> None:
            if name not in type(self).model_fields:
                super().__setattr__(name, value)
                return
            with _config_lock:
                if self is _pending_config:
                    get_global_config(**{name: value})
                else:
                    super().__setattr__(name, value)

    def update(self, **kwargs: object) -> None:
        """Validate and publish overrides as a single update."""
        if "zenoh_domain" in kwargs:
            kwargs.setdefault("domain_id", kwargs.pop("zenoh_domain"))
        with _config_lock:
            for key in kwargs:
                if key not in type(self).model_fields:
                    raise AttributeError(f"GlobalConfig has no field '{key}'")
            if self is _pending_config:
                get_global_config(**kwargs)
            elif kwargs:
                updated = type(self).model_validate({**self.model_dump(), **kwargs})
                self.__dict__.update(updated.__dict__)
                self.model_fields_set.update(kwargs)

    @property
    def zenoh_domain(self) -> str:
        """Deprecated alias for :attr:`domain_id`."""
        return self.domain_id

    @zenoh_domain.setter
    def zenoh_domain(self, value: str) -> None:
        self.domain_id = value

    @property
    def parsed_robot_ips(self) -> tuple[str, ...]:
        """Parse robot IPs without requiring them during blueprint discovery."""
        return tuple(x.strip() for x in (self.robot_ips or "").split(",") if x.strip())

    @property
    def processed_robot_ips(self) -> tuple[str, ...]:
        ips = self.parsed_robot_ips
        if error := require_robot_ips(ips):
            raise ValueError(error)
        return ips


# Default arguments and existing imports all hold this same model instance.
global_config = GlobalConfig.model_construct(domain_id="")
_pending_config = global_config
_config_lock = RLock()


def get_global_config(**overrides: Any) -> GlobalConfig:
    """Validate the shared settings in place when their effective values are known."""
    global _pending_config
    if _pending_config is not None or overrides:
        with _config_lock:
            if _pending_config is not None:
                validated = GlobalConfig(**overrides)
                GlobalConfig.__setstate__(global_config, validated.__getstate__())
                _pending_config = None
            elif overrides:
                global_config.update(**overrides)
    return global_config


def global_environment_names(*, qualified: bool = True) -> dict[str, str]:
    """Return spellings in model order, with bare names ahead of grouped names."""
    names: dict[str, str] = {}
    for field, info in GlobalConfig.model_fields.items():
        alias = info.validation_alias
        choices = alias.choices if isinstance(alias, AliasChoices) else (alias,)
        for name in (*choices, field):
            if isinstance(name, str):
                names[name.lower()] = field
    if qualified:
        names.update({f"g__{name}": field for name, field in names.items()})
    return names


def normalize_global_environment_name(name: str) -> str:
    """Normalize a lookup key for global_environment_names. Only grouped names allow hyphens."""
    name = name.lower()
    if name.startswith("g__"):
        name = name.replace("-", "_")
        # Domain aliases retain their historical rank and first-spelling tie break.
        return domain_env_alias(name) or name
    return name


_Value = TypeVar("_Value")


def canonicalize_global_mapping(
    values: Mapping[str, _Value], *, qualified: bool = False
) -> dict[str, _Value]:
    """Resolve aliases in one source, preserving unrelated keys for their own parsers."""
    names = global_environment_names(qualified=qualified)
    present: dict[str, _Value] = {}
    result: dict[str, _Value] = {}
    for key, value in values.items():
        name = normalize_global_environment_name(key) if qualified else key.lower()
        if name in names:
            present.setdefault(name, value)
        else:
            result[key] = value
    for name, field in names.items():
        if name in present:
            result.setdefault(field, present[name])
    return result


def _environment_values(values: Mapping[str, str | None]) -> dict[str, str]:
    return canonicalize_global_mapping(
        {key: value for key, value in values.items() if value is not None}, qualified=True
    )


def require_robot_ips(ips: tuple[str, ...]) -> str | None:
    """Validate the IPs used to compose a blueprint, independent of runtime globals."""
    if not ips:
        return "No robot IPs specified. Set ROBOT_IPS or --robot-ips to at least one IP."
    return None
