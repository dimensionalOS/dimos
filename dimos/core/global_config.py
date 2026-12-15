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

import importlib.util
import os
from pathlib import Path
from typing import Any, Literal, TypeAlias

from pydantic import AliasChoices, Field, ValidationInfo, field_validator
from pydantic_settings import (
    BaseSettings,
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
from dimos.visualization.rerun.constants import ViewerBackend

TransportBackend: TypeAlias = Literal["lcm", "zenoh"]
# How one zenoh session joins the network.
ZenohMode: TypeAlias = Literal["peer", "client", "router"]
# How every session in every process joins it. A router binds a port only one
# process can hold, so it is pinned on the one session that owns that port.
ZenohProcessMode: TypeAlias = Literal["peer", "client"]

# Backward-compatible alias for DOMAIN_ID_PATTERN.
ZENOH_DOMAIN_PATTERN = DOMAIN_ID_PATTERN

# pytest exports PYTEST_VERSION to the whole process tree. Tests must not pick up
# a developer's .env (ROBOT_IP, SIMULATION, ...); dimos/conftest.py exports the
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


class GlobalConfig(BaseSettings):
    robot_ip: str | None = None
    robot_ips: str | None = None
    simulation: str = ""
    replay: bool = False
    replay_db: str = "8a19846a0adf5755815fd039492c0255/go2_short"
    record: Literal["", "sqlite", "mcap"] = ""
    record_engine: Literal["python", "rust"] = Field(default="python", validate_default=True)
    record_topics: str = "*"  # comma-separated globs on the topic slug (/a/b -> a_b)
    record_encoding_threads: int | None = Field(default=None, ge=1)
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
    # rerun is the `visualization` extra; without it there is no viewer
    viewer: ViewerBackend = "rerun" if importlib.util.find_spec("rerun") else "none"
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
    rpc_local: bool = False
    """Let web pages call every RPC of every module, except lifecycle methods
    such as stop, with no declarations. Only for a relay on this machine: a
    start against any other relay fails."""

    model_config = SettingsConfigDict(
        env_file_encoding="utf-8",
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
            # Keep the first spelling of each alias, then let AliasChoices rank them.
            normalized: dict[str, str | None] = {}
            for name, value in source.env_vars.items():
                if value is not None:
                    normalized.setdefault(domain_env_alias(name) or name, value)
            source.env_vars = normalized
        return (init_settings, env_settings, dotenv_settings, file_secret_settings)

    @field_validator("record_engine")
    @classmethod
    def _validate_record_engine(cls, value: str, info: ValidationInfo) -> str:
        if info.data.get("record") == "mcap" and value != "rust":
            raise ValueError("MCAP recording requires --record-engine rust")
        return value

    @field_validator("record_encoding_threads")
    @classmethod
    def _validate_record_encoding_threads(
        cls, value: int | None, info: ValidationInfo
    ) -> int | None:
        if value is not None and info.data.get("record_engine") != "rust":
            raise ValueError("--record-encoding-threads is valid only with --record-engine rust")
        return value

    def update(self, **kwargs: object) -> None:
        """Update config fields in place."""
        if "zenoh_domain" in kwargs:
            zenoh_domain = kwargs.pop("zenoh_domain")
            kwargs.setdefault("domain_id", zenoh_domain)
        for key, value in kwargs.items():
            if key not in type(self).model_fields:
                raise AttributeError(f"GlobalConfig has no field '{key}'")
            setattr(self, key, value)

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


global_config = GlobalConfig()


def require_robot_ips(ips: tuple[str, ...]) -> str | None:
    """Validate the IPs used to compose a blueprint, independent of runtime globals."""
    if not ips:
        return "No robot IPs specified. Set ROBOT_IPS or --robot-ips to at least one IP."
    return None
