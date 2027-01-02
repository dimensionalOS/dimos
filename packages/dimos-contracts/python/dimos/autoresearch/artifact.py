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

"""Portable candidate files, validated before their owning runtime executes them.

Autoresearch still snapshots one opaque file. This optional ZIP format binds a
payload to its runtime, I/O contract and exact Python dependencies. The runtime
owns the contract's schema; this module does not interpret robot commands.
"""

from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
from importlib.metadata import distribution, distributions as installed_distributions, version
import json
from pathlib import Path, PurePosixPath
import platform
import tempfile
from typing import Literal
from zipfile import ZIP_STORED, ZipFile, ZipInfo

from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

MANIFEST = "candidate.json"


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        result = hashlib.sha256()
        while block := stream.read(1024 * 1024):
            result.update(block)
        return result.hexdigest()


def relative_name(name: str) -> str:
    path = PurePosixPath(name)
    if (
        not name
        or path.is_absolute()
        or ".." in path.parts
        or "\\" in name
        or ":" in name
        or "\x00" in name
        or path.as_posix() != name
        or name in (".", MANIFEST)
    ):
        raise ValueError(f"Invalid candidate payload path: {name!r}")
    return name


class SourceRequirement(BaseModel):
    """Immutable VCS origin recorded by the normal Python installer."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    repository: str
    revision: str
    subdirectory: str = ""


class RuntimeRequirements(BaseModel):
    """Exact interpreter major.minor and installed distribution versions."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    python: str = Field(pattern=r"^\d+\.\d+$")
    distributions: dict[str, str]
    sources: dict[str, SourceRequirement] = Field(default_factory=dict)

    @classmethod
    def installed(cls, *distributions: str) -> Self:
        sources = {}
        for name in distributions:
            # A checkout's egg-info can precede an editable distribution's
            # dist-info on sys.path. Inspect every visible origin so launch
            # location cannot hide the installer-recorded local override.
            metadata = [distribution(name), *installed_distributions(name=name)]
            origins = [json.loads(item.read_text("direct_url.json") or "null") for item in metadata]
            pinned: set[tuple[str, str, str]] = set()
            for origin in origins:
                if origin is None:
                    continue
                if "dir_info" in origin:
                    raise ValueError(f"Candidate dependency {name} is a local source override")
                if "vcs_info" in origin:
                    pinned.add(
                        (
                            origin["url"],
                            origin["vcs_info"]["commit_id"],
                            origin.get("subdirectory", ""),
                        )
                    )
            if len(pinned) > 1:
                raise ValueError(f"Candidate dependency {name} has conflicting source metadata")
            if pinned:
                repository, revision, subdirectory = pinned.pop()
                sources[name] = SourceRequirement(
                    repository=repository, revision=revision, subdirectory=subdirectory
                )
        return cls(
            python=".".join(platform.python_version_tuple()[:2]),
            distributions={name: version(name) for name in distributions},
            sources=sources,
        )

    def validate_installed(self) -> None:
        actual = type(self).installed(*self.distributions)
        if actual != self:
            raise ValueError(
                f"Candidate runtime dependencies differ: required {self.model_dump()}, "
                f"installed {actual.model_dump()}"
            )


class CandidateManifest(BaseModel):
    """The payload and its interpretation are frozen together.

    Attributes:
        runtime: Versioned identity of the installed payload loader.
        entrypoint: Relative program, model or configuration file.
        contract: Relative I/O contract, interpreted by the payload loader.
        files: Every payload path and its SHA-256 digest.
        source_revision: Source revision of the candidate producer.
    """

    model_config = ConfigDict(extra="forbid", frozen=True)
    schema_version: Literal[1] = 1
    runtime: str = Field(min_length=1)
    entrypoint: str
    contract: str
    files: dict[str, str] = Field(min_length=1)
    requirements: RuntimeRequirements
    source_revision: str = Field(min_length=1)
    parents: tuple[str, ...] = ()

    @model_validator(mode="after")
    def validate_payload(self) -> Self:
        for name, checksum in self.files.items():
            relative_name(name)
            if len(checksum) != 64 or any(c not in "0123456789abcdef" for c in checksum):
                raise ValueError(f"Invalid SHA-256 for {name}")
        if self.entrypoint not in self.files or self.contract not in self.files:
            raise ValueError("Entry point and I/O contract must be hashed payload files")
        for parent in self.parents:
            if len(parent) != 64 or any(c not in "0123456789abcdef" for c in parent):
                raise ValueError("Parent identities must be SHA-256 digests")
        return self


def pack_candidate(
    destination: Path,
    files: Mapping[str, Path],
    *,
    runtime: str,
    entrypoint: str,
    contract: str,
    requirements: RuntimeRequirements,
    source_revision: str,
    parents: tuple[str, ...] = (),
) -> CandidateManifest:
    """Package explicitly selected files; Session.submit retains snapshot ownership."""
    manifest = CandidateManifest(
        runtime=runtime,
        entrypoint=entrypoint,
        contract=contract,
        files={name: digest(path) for name, path in files.items()},
        requirements=requirements,
        source_revision=source_revision,
        parents=parents,
    )
    with ZipFile(destination, "x", compression=ZIP_STORED) as archive:
        archive.writestr(ZipInfo(MANIFEST), manifest.model_dump_json())
        for name in sorted(files):
            with files[name].open("rb") as source, archive.open(ZipInfo(name), "w") as target:
                while block := source.read(1024 * 1024):
                    target.write(block)
    return manifest


@dataclass(frozen=True)
class ResolvedCandidate:
    manifest: CandidateManifest
    root: Path

    @property
    def entrypoint(self) -> Path:
        return self.root / self.manifest.entrypoint

    @property
    def contract(self) -> Path:
        return self.root / self.manifest.contract


@contextmanager
def open_candidate(
    path: Path, *, runtime: str, contract: bytes, max_bytes: int = 2 * 1024**3
) -> Iterator[ResolvedCandidate]:
    """Validate all content and compatibility before yielding an execution input.

    The caller supplies its supported contract, including units, frames, feature
    order and timing. Exact contract bytes must match. Temporary payloads remain
    alive for the execution scope and are removed even when execution raises.
    """
    with ZipFile(path) as archive:
        names = archive.namelist()
        if len(set(names)) != len(names):
            raise ValueError("Candidate contains duplicate archive entries")
        if sum(item.file_size for item in archive.infolist()) > max_bytes:
            raise ValueError("Candidate exceeds the configured payload size limit")
        manifest = CandidateManifest.model_validate_json(archive.read(MANIFEST))
        if set(names) != {MANIFEST, *manifest.files}:
            raise ValueError("Candidate archive contents differ from its manifest")
        if manifest.runtime != runtime:
            raise ValueError(f"Candidate requires runtime {manifest.runtime!r}, not {runtime!r}")
        if manifest.files[manifest.contract] != hashlib.sha256(contract).hexdigest():
            raise ValueError("Candidate observation/action contract differs from the runtime")
        manifest.requirements.validate_installed()
        with tempfile.TemporaryDirectory(prefix="dimos-candidate-") as temporary:
            root = Path(temporary)
            for name, checksum in manifest.files.items():
                destination = root / name
                destination.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(name) as source, destination.open("xb") as target:
                    while block := source.read(1024 * 1024):
                        target.write(block)
                if digest(destination) != checksum:
                    raise ValueError(f"Candidate payload checksum mismatch: {name}")
            yield ResolvedCandidate(manifest=manifest, root=root)
