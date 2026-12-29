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

from argparse import Namespace

import pytest

from dimos.hardware.sensors.lidar.pointlio.scripts import pcap_to_db
from dimos.hardware.sensors.lidar.pointlio.scripts.pcap_to_db import _resolve_db_path
from dimos.utils import data


@pytest.mark.parametrize("rate", ["0", "-1", "nan", "inf"])
def test_invalid_rate_stops_before_conversion(rate, mocker, capsys):
    run = mocker.patch.object(pcap_to_db, "_run")
    with pytest.raises(SystemExit) as error:
        pcap_to_db.main(["--pcap", "capture.pcap", "--rate", rate])
    assert error.value.code == 2
    assert "--rate" in capsys.readouterr().err.splitlines()[-1]
    run.assert_not_called()


def test_published_database_appends_to_the_same_writable_copy(tmp_path, monkeypatch):
    reference = "0" * 32 + "/recording.db"
    packaged = tmp_path / "packaged"
    source = packaged / reference
    source.parent.mkdir(parents=True)
    source.write_bytes(b"published")
    monkeypatch.setenv("DIMOS_DATA_DIR", str(packaged))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")
    args = Namespace(db=reference)

    working = _resolve_db_path(args, tmp_path / "capture.pcap")
    with working.open("ab") as output:
        output.write(b" and new frames")

    assert (
        _resolve_db_path(args, tmp_path / "capture.pcap").read_bytes()
        == b"published and new frames"
    )
    assert source.read_bytes() == b"published"
    assert working == tmp_path / "state" / reference


def test_missing_published_database_cannot_start_a_blank_recording(tmp_path, monkeypatch):
    monkeypatch.setenv("DIMOS_DATA_DIR", str(tmp_path))
    with pytest.raises(FileNotFoundError):
        _resolve_db_path(Namespace(db="0" * 32 + "/absent.db"), tmp_path / "capture.pcap")
