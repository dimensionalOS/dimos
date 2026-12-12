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

"""Experimental native recorder for high-throughput LCM-backed memory streams."""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import stat
from typing import Annotated, Any, Literal, TypeAlias

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from dimos.constants import WRITE_ROOT
from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.type.recording import OnExisting
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.data import backup_file, writable_data_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_SUPPORTED_NATIVE_CODECS = {"lcm", "jpeg", "lz4+lcm", "json"}


def _source_digest(root: Path) -> bytes:
    """Compare the entries and file attributes preserved in a Nix source tree."""

    def raise_walk_error(error: OSError) -> None:
        raise error

    digest = hashlib.sha256()
    for parent, directories, files in os.walk(root, onerror=raise_walk_error):
        directory = Path(parent)
        if directory == root:
            # Nix outputs and local build trees are outside the recorder package inputs.
            ignored = {"target", "build", "result", "__pycache__"}
            # bin/native-modules also writes result-tests and result-lint out-links.
            ignored.update(
                name
                for name in directories + files
                if name.startswith("result-") and (directory / name).is_symlink()
            )
            directories[:] = [name for name in directories if name not in ignored]
            files = [name for name in files if name not in ignored]
        directories.sort()
        for name in sorted(files + directories):
            path = directory / name
            digest.update(os.fsencode(path.relative_to(root)) + b"\0")
            mode = path.lstat().st_mode
            if stat.S_ISDIR(mode):
                digest.update(b"D")
            elif stat.S_ISLNK(mode):
                digest.update(b"L" + os.fsencode(os.readlink(path)) + b"\0")
            elif stat.S_ISREG(mode):
                digest.update(b"X" if mode & stat.S_IXUSR else b"F")
                digest.update(hashlib.sha256(path.read_bytes()).digest())
            else:
                raise RuntimeError(f"Unsupported file type in recorder sources: {path}")
    return digest.digest()


class RustStreamSpec(BaseModel):
    """Fully resolved stream settings sent to the native process."""

    port: str
    name: str
    payload_type: str
    codec: str
    timestamp_field: str | None = None
    json_schema: dict[str, Any] | None = None

    @model_validator(mode="after")
    def _json_options(self) -> RustStreamSpec:
        if self.codec != "json" and (
            self.timestamp_field is not None or self.json_schema is not None
        ):
            raise ValueError("JSON options require the json codec")
        return self


class RustStoreConfig(BaseModel):
    """Artifact path shared by native recording-store configurations."""

    model_config = ConfigDict(validate_default=True)

    kind: str
    path: str = Field(description="Absolute path of the recording artifact.")

    @field_validator("path", mode="before")
    @classmethod
    def _resolve_path(cls, value: str | os.PathLike[str]) -> str:
        path = Path(os.fspath(value))
        if not path.is_absolute():
            path = WRITE_ROOT / path
        return str(path)


class RustSqliteStoreConfig(RustStoreConfig):
    """Write a Python-compatible Mem2 SQLite artifact."""

    kind: Literal["sqlite"] = "sqlite"
    path: str = "recording.db"


class RustMcapAttachment(BaseModel):
    """A source file and its name and media type inside the MCAP."""

    name: str
    media_type: str
    path: str

    @field_validator("path", mode="before")
    @classmethod
    def _resolve_path(cls, value: str | os.PathLike[str]) -> str:
        return RustStoreConfig._resolve_path(value)


class RustMcapStoreConfig(RustStoreConfig):
    """Write storage-encoded observations to an indexed, compressed MCAP artifact.

    ``attachments`` optionally embeds source files as-is under the supplied names
    and media types. Relative source paths are resolved like the artifact path.
    A missing or unreadable source file prevents the native writer from opening
    the MCAP.
    """

    kind: Literal["mcap"] = "mcap"
    path: str = "recording.mcap"
    attachments: list[RustMcapAttachment] = Field(default_factory=list)


RustRecordingStoreConfig: TypeAlias = Annotated[
    RustSqliteStoreConfig | RustMcapStoreConfig,
    Field(discriminator="kind"),
]


class RustRecorderConfig(NativeModuleConfig):
    """Configuration for :class:`RustRecorder`.

    Python owns artifact lifecycle and stream registration. The native process
    receives only ``store``, ``encoding_threads``, and the internally resolved
    ``streams`` list over stdin.
    """

    executable: str = "result/bin/dimos-memory-recorder"
    build_command: str | None = "nix build -L path:."
    source_dir: str | None = "dimos/experimental/memory/rust"
    stdin_config: bool = True

    store: RustRecordingStoreConfig = Field(
        default_factory=RustSqliteStoreConfig,
        description="Record-only native storage backend and artifact path.",
    )
    on_existing: OnExisting = Field(
        default=OnExisting.BACKUP,
        exclude=True,
        description="How Python prepares an artifact path that already exists.",
    )
    backup_keep_last: int = Field(
        default=10,
        ge=0,
        exclude=True,
        description="Maximum rotated artifacts retained when on_existing is backup.",
    )
    record_tf: bool = Field(
        default=True,
        exclude=True,
        description="Record the connected TF input as the 'tf' stream.",
    )
    stream_remapping: dict[str, str] = Field(
        default_factory=dict,
        exclude=True,
        description="Map input port names to artifact stream names.",
    )
    stream_timestamp_fields: dict[str, str] = Field(default_factory=dict, exclude=True)
    stream_json_schemas: dict[str, dict[str, Any]] = Field(default_factory=dict, exclude=True)

    stream_codecs: dict[str, str] = Field(
        default_factory=dict,
        exclude=True,
        description="Per-stream Python Memory codec IDs.",
    )
    encoding_threads: int = Field(
        default=4,
        ge=1,
        description="CPU workers for transport decoding and storage encoding.",
    )
    streams: list[RustStreamSpec] = Field(
        default_factory=list,
        init=False,
        description="Resolved stream plan populated internally before native launch.",
    )

    @model_validator(mode="after")
    def _stdin_only(self) -> RustRecorderConfig:
        if self.extra_args:
            raise ValueError("RustRecorder is stdin-only and does not accept extra_args")
        return self

    def prepare_executable(
        self, cwd: str | None, exe: Path, module: str, *, build_native: bool
    ) -> Path:
        if (
            cwd is None
            or self.prebuilt_executable() is not None
            or self.build_command != RustRecorderConfig.model_fields["build_command"].default
        ):
            return super().prepare_executable(cwd, exe, module, build_native=build_native)

        source_dir = Path(cwd)

        def matches(binary: Path) -> bool:
            source = binary.parent.parent / "recorder-source"
            return (
                binary.is_file()
                and os.access(binary, os.X_OK)
                and source.is_dir()
                and _source_digest(source) == _source_digest(source_dir)
            )

        # Resolve the link once per candidate so the source and the process refer to one package.
        binary = exe.resolve()
        if not build_native and not self.auto_build and matches(binary):
            return binary
        super().prepare_executable(cwd, exe, module, build_native=True)
        binary = exe.resolve()
        if not matches(binary):
            raise RuntimeError(
                f"{module} build at {binary} does not match recorder sources in {cwd}"
            )
        return binary

    def to_config_dict(self) -> dict[str, Any]:
        config = super().to_config_dict()
        # Older recorder binaries reject unknown stream fields, even null ones.
        config["streams"] = [stream.model_dump(exclude_none=True) for stream in self.streams]
        return config


class RustRecorder(NativeModule):
    """Experimentally record connected ``In`` ports to native SQLite or MCAP.

    This API is under active evaluation and may change without compatibility
    aliases until it is promoted out of :mod:`dimos.experimental`.

    Subclass this recorder and declare the streams to capture, just like the
    Python :class:`dimos.memory.module.Recorder`::

        class CameraRecorder(RustRecorder):
            color_image: In[Image]

    Both stores use the Python Mem2 codec configuration: images default to
    JPEG, and ``stream_codecs`` may select ``lcm`` or ``lz4+lcm``. MCAP uses
    indexed Zstd chunks around those storage-encoded observations. The native
    path preserves source timestamps for common stamped message types. Other
    LCM messages use their reception timestamp. Spatial pose attachment is not
    supported yet.
    """

    config: RustRecorderConfig
    # The Rust recorder answers start and stop itself, so stop waits for it to finalize the file.
    native_lifecycle = True
    tf: In[TFMessage]

    @rpc
    def build(self) -> None:
        # In replay the process gets no streams, so it never touches the recording being replayed.
        if self.config.g.replay:
            logger.info(
                "Replay mode active; native recorder disabled",
                artifact_path=self.config.store.path,
            )
        specs = [] if self.config.g.replay else self._stream_specs()
        # Before super().build(), which launches the process that opens the store.
        if specs:
            self._prepare_store(specs)
        self.config.streams = specs
        super().build()

    def _stream_specs(self) -> list[RustStreamSpec]:
        specs: list[RustStreamSpec] = []
        for port_name, port in self.inputs.items():
            if getattr(port, "_transport", None) is None:
                continue
            if port is self.tf:
                if self.config.record_tf:
                    specs.append(
                        RustStreamSpec(
                            port=port_name,
                            name="tf",
                            payload_type=f"{TFMessage.__module__}.{TFMessage.__qualname__}",
                            codec="lcm",
                        )
                    )
                continue

            stream_name = self.config.stream_remapping.get(port_name, port_name)
            codec = self.config.stream_codecs.get(stream_name, self._default_codec(port.type))
            self._validate_codec(stream_name, port.type, codec)
            specs.append(
                RustStreamSpec(
                    port=port_name,
                    name=stream_name,
                    payload_type=f"{port.type.__module__}.{port.type.__qualname__}",
                    codec=codec,
                    timestamp_field=self.config.stream_timestamp_fields.get(stream_name),
                    json_schema=self.config.stream_json_schemas.get(stream_name),
                )
            )

        names = [spec.name for spec in specs]
        duplicates = sorted({name for name in names if names.count(name) > 1})
        if duplicates:
            raise ValueError(f"Duplicate recorded stream names: {duplicates}")
        if not specs:
            logger.warning("Native recorder has no connected streams")
        return specs

    def _collect_topics(self) -> dict[str, str]:
        topics = super()._collect_topics()
        enabled_ports = {spec.port for spec in self.config.streams}
        return {port: topic for port, topic in topics.items() if port in enabled_ports}

    @staticmethod
    def _default_codec(payload_type: type[Any]) -> str:
        if issubclass(payload_type, Image):
            return "jpeg"
        if hasattr(payload_type, "lcm_encode") and hasattr(payload_type, "lcm_decode"):
            return "lcm"
        raise TypeError(
            f"RustRecorder only supports LCM-backed messages, got {payload_type.__qualname__}"
        )

    @staticmethod
    def _validate_codec(stream_name: str, payload_type: type[Any], codec: str) -> None:
        if codec not in _SUPPORTED_NATIVE_CODECS:
            raise ValueError(
                f"Unsupported native codec {codec!r} for stream {stream_name!r}; "
                f"choose one of {sorted(_SUPPORTED_NATIVE_CODECS)}"
            )
        if codec == "json" and payload_type is not String:
            raise TypeError("JSON codec requires std_msgs.String")
        if codec == "jpeg" and not issubclass(payload_type, Image):
            raise TypeError(f"JPEG codec requires Image, got {payload_type.__qualname__}")
        if not hasattr(payload_type, "lcm_encode") or not hasattr(payload_type, "lcm_decode"):
            raise TypeError(
                f"Native codec {codec!r} requires an LCM-backed type, "
                f"got {payload_type.__qualname__}"
            )

    def _prepare_store(self, specs: list[RustStreamSpec]) -> None:
        path = writable_data_path(self.config.store.path)
        if self.config.store.kind == "mcap" and self.config.on_existing is OnExisting.APPEND:
            raise ValueError("MCAP append is unsupported; choose overwrite, backup, or error")
        if path.exists():
            if self.config.on_existing is OnExisting.OVERWRITE:
                path.unlink()
                logger.info("Deleted existing recording", artifact_path=str(path))
            elif self.config.on_existing is OnExisting.BACKUP:
                backup = backup_file(path, keep_last=self.config.backup_keep_last)
                logger.info(
                    "Rotated existing recording",
                    artifact_path=str(path),
                    backup_path=str(backup) if backup is not None else None,
                )
            elif self.config.on_existing is OnExisting.ERROR:
                raise FileExistsError(f"Recording already exists: {path}")

        path.parent.mkdir(parents=True, exist_ok=True)
        if self.config.store.kind == "mcap":
            return

        with SqliteStore(path=str(path)) as store:
            if self.config.on_existing is OnExisting.APPEND:
                existing = set(store.list_streams())
                for name in {spec.name for spec in specs}.intersection(existing):
                    store.delete_stream(name)

            ports = self.inputs
            for spec in specs:
                tf_payload_type = f"{TFMessage.__module__}.{TFMessage.__qualname__}"
                payload_type = (
                    TFMessage if spec.payload_type == tf_payload_type else ports[spec.port].type
                )
                store.stream(spec.name, payload_type, codec=spec.codec)

    def _argv(self, _topics: dict[str, str]) -> list[str]:
        """Launch the stdin-only recorder without topic or configuration arguments."""
        return [self._executable]
