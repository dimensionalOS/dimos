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

import json
from zipfile import ZipFile

from pydantic import ValidationError
import pytest

from dimos.autoresearch.artifact import (
    CandidateManifest,
    RuntimeRequirements,
    open_candidate,
    pack_candidate,
)


@pytest.fixture
def candidate(tmp_path):
    contract = tmp_path / "io.json"
    contract.write_text('{"frame":"world","units":"metres","period_s":0.02}')
    payload = tmp_path / "policy.json"
    payload.write_text('{"gain":0.4}')
    model = tmp_path / "model.bin"
    model.write_bytes(b"model payload")
    bundle = tmp_path / "candidate.zip"
    manifest = pack_candidate(
        bundle,
        {"io.json": contract, "policy.json": payload, "weights/model.bin": model},
        runtime="test-policy/v1",
        entrypoint="policy.json",
        contract="io.json",
        requirements=RuntimeRequirements.installed("pydantic"),
        source_revision="a" * 40,
    )
    return bundle, contract, manifest


def test_candidate_runs_after_source_files_are_removed(candidate, tmp_path):
    bundle, contract, manifest = candidate
    (tmp_path / "policy.json").unlink()
    (tmp_path / "model.bin").unlink()
    with open_candidate(
        bundle, runtime="test-policy/v1", contract=contract.read_bytes()
    ) as resolved:
        assert resolved.manifest == manifest
        assert (resolved.root / "weights/model.bin").read_bytes() == b"model payload"
        assert json.loads(resolved.entrypoint.read_text()) == {"gain": 0.4}


def test_payload_is_removed_after_execution_error(candidate):
    bundle, contract, _ = candidate
    with pytest.raises(RuntimeError, match="execution failed"):
        with open_candidate(
            bundle, runtime="test-policy/v1", contract=contract.read_bytes()
        ) as resolved:
            payload = resolved.entrypoint
            raise RuntimeError("execution failed")
    assert not payload.exists()


@pytest.mark.parametrize(
    "runtime,contract_text,reason",
    [
        ("another-runtime/v1", None, "requires runtime"),
        (
            "test-policy/v1",
            '{"frame":"pelvis","units":"metres","period_s":0.02}',
            "contract differs",
        ),
        (
            "test-policy/v1",
            '{"frame":"world","units":"millimetres","period_s":0.02}',
            "contract differs",
        ),
        ("test-policy/v1", '{"frame":"world","units":"metres","period_s":0.1}', "contract differs"),
    ],
)
def test_incompatible_contract_is_rejected_before_execution(
    candidate, runtime, contract_text, reason
):
    bundle, contract, _ = candidate
    if contract_text is not None:
        contract.write_text(contract_text)
    with pytest.raises(ValueError, match=reason):
        with open_candidate(bundle, runtime=runtime, contract=contract.read_bytes()):
            pytest.fail("incompatible candidate reached execution")


def test_tampered_model_rejected_before_execution(candidate, tmp_path):
    bundle, contract, _ = candidate
    damaged = tmp_path / "damaged.zip"
    with ZipFile(bundle) as original, ZipFile(damaged, "w") as target:
        for name in original.namelist():
            target.writestr(name, b"changed" if name.endswith("model.bin") else original.read(name))
    with pytest.raises(ValueError, match="checksum mismatch"):
        with open_candidate(damaged, runtime="test-policy/v1", contract=contract.read_bytes()):
            pytest.fail("tampered candidate reached execution")


def test_dependency_mismatch_rejected(candidate, monkeypatch):
    bundle, contract, _ = candidate
    monkeypatch.setattr("dimos.autoresearch.artifact.version", lambda _: "0.0.0")
    with pytest.raises(ValueError, match="dependencies differ"):
        with open_candidate(bundle, runtime="test-policy/v1", contract=contract.read_bytes()):
            pytest.fail("incompatible dependency reached execution")


def test_same_version_different_source_commit_is_rejected(mocker):
    metadata = mocker.patch("dimos.autoresearch.artifact.distribution").return_value
    origin = {"url": "https://example.com/runtime", "vcs_info": {"commit_id": "a" * 40}}
    metadata.read_text.return_value = json.dumps(origin)
    requirements = RuntimeRequirements.installed("pydantic")
    origin["vcs_info"]["commit_id"] = "b" * 40
    metadata.read_text.return_value = json.dumps(origin)
    with pytest.raises(ValueError, match="dependencies differ"):
        requirements.validate_installed()


def test_local_source_override_is_not_a_reproducible_dependency(mocker):
    metadata = mocker.patch("dimos.autoresearch.artifact.distribution").return_value
    metadata.read_text.return_value = json.dumps(
        {"url": "file:///temporary", "dir_info": {"editable": True}}
    )
    with pytest.raises(ValueError, match="local source override"):
        RuntimeRequirements.installed("pydantic")


@pytest.mark.parametrize("name", ["../escape", "/absolute", "a/../escape", "a\\escape"])
def test_unsafe_payload_paths_are_rejected(candidate, name):
    _, _, manifest = candidate
    declaration = manifest.model_dump()
    declaration["files"][name] = "a" * 64
    with pytest.raises(ValidationError, match="payload path"):
        CandidateManifest.model_validate(declaration)


def test_unknown_versions_and_fields_are_rejected(candidate):
    _, _, manifest = candidate
    declaration = manifest.model_dump()
    declaration["schema_version"] = 2
    with pytest.raises(ValidationError):
        CandidateManifest.model_validate(declaration)
    declaration = manifest.model_dump()
    declaration["silent_action_conversion"] = "degrees"
    with pytest.raises(ValidationError, match="Extra inputs"):
        CandidateManifest.model_validate(declaration)


def test_archive_size_limit_prevents_materialization(candidate):
    bundle, contract, _ = candidate
    with pytest.raises(ValueError, match="size limit"):
        with open_candidate(
            bundle, runtime="test-policy/v1", contract=contract.read_bytes(), max_bytes=1
        ):
            pytest.fail("oversized candidate reached execution")


def test_checkout_metadata_cannot_hide_editable_installation(mocker):
    selected = mocker.patch("dimos.autoresearch.artifact.distribution").return_value
    selected.read_text.return_value = None
    installed = mocker.Mock()
    installed.read_text.return_value = json.dumps(
        {"url": "file:///checkout", "dir_info": {"editable": True}}
    )
    mocker.patch(
        "dimos.autoresearch.artifact.installed_distributions", return_value=[selected, installed]
    )
    with pytest.raises(ValueError, match="local source override"):
        RuntimeRequirements.installed("pydantic")


def test_conflicting_installer_origins_are_rejected(mocker):
    first = mocker.patch("dimos.autoresearch.artifact.distribution").return_value
    first.read_text.return_value = json.dumps(
        {"url": "https://example.com/runtime", "vcs_info": {"commit_id": "a" * 40}}
    )
    second = mocker.Mock()
    second.read_text.return_value = json.dumps(
        {"url": "https://example.com/runtime", "vcs_info": {"commit_id": "b" * 40}}
    )
    mocker.patch("dimos.autoresearch.artifact.installed_distributions", return_value=[second])
    with pytest.raises(ValueError, match="conflicting source metadata"):
        RuntimeRequirements.installed("pydantic")
