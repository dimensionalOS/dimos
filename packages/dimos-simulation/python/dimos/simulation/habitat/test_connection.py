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

"""The wrapper that starts Habitat's Python gets the path of server.py from the connection."""

from pathlib import Path

from pytest_mock import MockerFixture

from dimos.core.native_module import NativeModule
from dimos.simulation.habitat.connection import (
    SERVER_VARIABLE,
    HabitatConnection,
    HabitatConnectionConfig,
)

# What install.sh wrote before the code moved into its package.
OLD_WRAPPER = (
    '#!/bin/sh\nexec "/x/env/bin/python" "/x/dimos/simulation/habitat/nix/../server.py" "$@"\n'
)
WRAPPER = f'#!/bin/sh\nexec "/x/env/bin/python" "${SERVER_VARIABLE}" "$@"\n'


def test_the_connection_names_the_server_next_to_it() -> None:
    server = Path(HabitatConnectionConfig().extra_env[SERVER_VARIABLE])

    assert server.name == "server.py"
    assert server.is_file()


def test_a_wrapper_with_the_old_path_of_the_server_is_built_again(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    build = mocker.patch.object(NativeModule, "_maybe_build")
    wrapper = tmp_path / "target/habitat/habitat-native"
    wrapper.parent.mkdir(parents=True)
    wrapper.write_text(OLD_WRAPPER)
    module = HabitatConnection()
    try:
        module._prepare_native()

        assert not wrapper.exists()
        build.assert_called_once_with()

        wrapper.write_text(WRAPPER)
        module._prepare_native(force=True)

        assert wrapper.exists()
    finally:
        module.stop()
