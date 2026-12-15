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

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from dimos import DIMOS_PROJECT_ROOT


@pytest.mark.parametrize("checkout", [True, False], ids=["checkout", "installed"])
def test_working_files_use_the_checkout_or_state_directory(
    tmp_path: Path, checkout: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "dimos").symlink_to(DIMOS_PROJECT_ROOT / "dimos")
    if checkout:
        (tmp_path / ".git").mkdir()
    state_home = tmp_path / "state"
    monkeypatch.setenv("XDG_STATE_HOME", str(state_home))
    # a Desktop home without a config.yaml, so nothing names a recordings folder
    monkeypatch.setenv("DIMOS_APP", json.dumps({"home": str(tmp_path / "no-desktop")}))
    monkeypatch.delenv("DIMOS_RECORDINGS_DIR", raising=False)

    result = subprocess.check_output(
        [
            sys.executable,
            "-c",
            (
                "import json\nfrom dimos import constants as c\n"
                "print(json.dumps([c.IS_CHECKOUT, c.WRITE_ROOT, c.LOG_DIR, c.RECORDINGS_DIR, "
                "c.DOWNLOADS_DIR], default=str))"
            ),
        ],
        cwd=tmp_path,
        text=True,
    )

    root = tmp_path if checkout else state_home / "dimos"
    assert json.loads(result) == [
        checkout,
        str(root),
        str(root / "logs"),
        str(root / "recordings"),
        str(root / "downloads"),
    ]


def recordings_dir(env: dict[str, str]) -> tuple[str, str]:
    """RECORDINGS_DIR as a fresh process sees it under `env`, and what it logged."""
    done = subprocess.run(
        [sys.executable, "-c", "from dimos import constants as c\nprint(c.RECORDINGS_DIR)"],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return done.stdout.strip(), done.stderr


def test_recordings_go_to_desktops_folder_then_the_variable_then_config_yaml_then_the_write_root(
    tmp_path: Path,
) -> None:
    base = {
        key: value
        for key, value in os.environ.items()
        if key not in ("DIMOS_APP", "DIMOS_RECORDINGS_DIR")
    }
    home, variable = tmp_path / "home", tmp_path / "variable"
    home.mkdir()
    (home / "config.yaml").write_text("recordings:\n  dir: ~/from-config\n")
    app = {"home": str(home)}
    everything = base | {
        "DIMOS_APP": json.dumps(app | {"recordingsDir": "~/from-desktop"}),
        "DIMOS_RECORDINGS_DIR": str(variable),
    }
    assert recordings_dir(everything)[0] == str(Path("~/from-desktop").expanduser())
    # the gateway's DIMOS_APP, without the folder (Desktop leaves it out when recordings.dir is unset)
    no_folder = everything | {"DIMOS_APP": json.dumps(app)}
    assert recordings_dir(no_folder)[0] == str(variable)
    without_variable = {
        key: value for key, value in no_folder.items() if key != "DIMOS_RECORDINGS_DIR"
    }
    assert recordings_dir(without_variable)[0] == str(Path("~/from-config").expanduser())
    # a relative one is under the checkout, as the gateway reads it
    (home / "config.yaml").write_text("recordings:\n  dir: elsewhere/recs\n")
    assert recordings_dir(without_variable)[0] == str(DIMOS_PROJECT_ROOT / "elsewhere" / "recs")
    # a config.yaml that won't read, or has no recordings.dir, is passed over
    for broken in ("recordings: [unclosed\n", "zenoh:\n  gossip: true\n", "just text\n"):
        (home / "config.yaml").write_text(broken)
        assert recordings_dir(without_variable)[0].endswith("recordings")
    shown, logged = recordings_dir(everything | {"DIMOS_APP": "{not json"})
    assert (shown, "DIMOS_APP is not JSON" in logged) == (str(variable), True)


def test_a_bad_config_yaml_is_logged_with_its_path_and_a_missing_one_is_not(tmp_path: Path) -> None:
    base = {
        key: value
        for key, value in os.environ.items()
        if key not in ("DIMOS_APP", "DIMOS_RECORDINGS_DIR")
    }
    env = base | {"DIMOS_APP": json.dumps({"home": str(tmp_path)})}
    assert "config.yaml" not in recordings_dir(env)[1]
    for broken in ("recordings: [unclosed\n", "just text\n"):
        (tmp_path / "config.yaml").write_text(broken)
        assert str(tmp_path / "config.yaml") in recordings_dir(env)[1]
