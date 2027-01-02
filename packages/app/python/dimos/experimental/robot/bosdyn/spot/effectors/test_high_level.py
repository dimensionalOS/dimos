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

import asyncio
import sys
import threading

import pytest
from pytest_mock import MockerFixture

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.experimental.robot.bosdyn.spot.config import CONTROL_RPC_TIMEOUT_S
from dimos.experimental.robot.bosdyn.spot.effectors.high_level import SpotHighLevel, _control_client
from dimos.robot.get_all_blueprints import get_by_name


@pytest.mark.parametrize(
    ("blueprint", "option", "field"),
    [
        ("spot", "--spothighlevel.password=example", "username"),
        ("spot-record", "--spothighlevel.username=operator", "password"),
    ],
)
def test_live_blueprints_require_both_credentials(blueprint, option, field) -> None:
    parser = BlueprintConfigParser(get_by_name(blueprint).solidify())
    with pytest.raises(BlueprintConfigError, match=rf"spothighlevel\.{field}: Field required"):
        parser.parse([option], environ={})


@pytest.mark.parametrize(
    ("username", "password", "field"),
    [(" ", "example", "username"), ("operator", "\t", "password")],
)
def test_python_build_rejects_blank_credentials_before_host_setup(
    username, password, field, mocker
) -> None:
    setup = mocker.patch(
        "dimos.core.coordination.module_coordinator._run_configurators",
        side_effect=AssertionError("reached host setup"),
    )
    with pytest.raises(BlueprintConfigError, match=rf"spothighlevel\.{field}: .*blank"):
        ModuleCoordinator.build(SpotHighLevel.blueprint(username=username, password=password))
    setup.assert_not_called()


def test_run_config_validates_environment_password_without_stripping_it() -> None:
    parser = BlueprintConfigParser(get_by_name("spot").solidify())
    options = ["--spothighlevel.username=operator"]
    with pytest.raises(BlueprintConfigError, match=r"spothighlevel\.password: .*blank"):
        parser.parse(options, environ={"SPOTHIGHLEVEL__PASSWORD": " "})

    parsed = parser.parse(options, environ={"SPOTHIGHLEVEL__PASSWORD": " example "})
    assert parsed.module_kwargs("spothighlevel")["password"] == " example "


def test_control_timeout_is_local_and_preserves_explicit_deadlines(mocker: MockerFixture) -> None:
    shared = mocker.Mock()
    client = _control_client(shared)
    client.call("setup")
    client.call("return lease", timeout=2)
    shared.call("other")
    assert shared.call.call_args_list == [
        mocker.call("setup", timeout=CONTROL_RPC_TIMEOUT_S),
        mocker.call("return lease", timeout=2),
        mocker.call("other"),
    ]


@pytest.mark.asyncio
@pytest.mark.parametrize("interrupt", ["estop", "lease", "power_on", "stand", "power_off"])
async def test_shutdown_waits_for_sdk_command(
    interrupt: str, mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    client = mocker.Mock()
    monkeypatch.setitem(sys.modules, "bosdyn.client", client)
    for service in ("estop", "image", "lease", "robot_command", "robot_state"):
        monkeypatch.setitem(sys.modules, f"bosdyn.client.{service}", getattr(client, service))

    robot = client.create_standard_sdk.return_value.create_robot.return_value
    module = SpotHighLevel(username="test", password="test", ip="fake")
    started = asyncio.Event()
    release = threading.Event()
    loop = asyncio.get_running_loop()
    order: list[str] = []

    def command(name: str) -> None:
        if interrupt == "power_off" and name == "stand":
            raise RuntimeError("Stand failed during setup")
        if name == interrupt:
            loop.call_soon_threadsafe(started.set)
            assert release.wait(5)
        order.append(name)

    if interrupt == "estop":
        client.estop.EstopEndpoint.return_value.force_simple_setup.side_effect = lambda: command(
            "estop"
        )
    if interrupt == "lease":
        robot.ensure_client.return_value.take.side_effect = lambda: command("lease")
    robot.power_on.side_effect = lambda **kwargs: command("power_on")
    client.robot_command.blocking_stand.side_effect = lambda *args, **kwargs: command("stand")
    client.robot_command.blocking_sit.side_effect = lambda *args, **kwargs: command("sit")
    robot.power_off.side_effect = lambda **kwargs: command("power_off")
    teardown = module._teardown

    async def record_teardown() -> None:
        order.append("teardown")
        await teardown()

    mocker.patch.object(module, "_teardown", side_effect=record_teardown)
    main = module.main()
    setup = asyncio.ensure_future(anext(main))
    try:
        await asyncio.wait_for(started.wait(), timeout=5)
        setup.cancel()
        # Let the setup task process cancellation and any teardown it schedules
        # while the SDK thread is still blocked.
        cancelled = asyncio.Event()
        loop.call_soon(cancelled.set)
        await cancelled.wait()
        if interrupt != "power_off":
            assert "teardown" not in order
        assert not setup.done()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await setup
        expected = ["power_on", "teardown", "power_off"]
        if interrupt == "stand":
            expected = ["power_on", "stand", "teardown", "sit", "power_off"]
        if interrupt in {"estop", "lease"}:
            expected = [interrupt, "teardown", "power_off"]
        assert order == expected
        if interrupt == "estop":
            client.lease.LeaseKeepAlive.assert_not_called()
        else:
            client.lease.LeaseKeepAlive.assert_called_once_with(mocker.ANY, return_at_exit=True)
            client.lease.LeaseKeepAlive.return_value.shutdown.assert_called_once()
        client.estop.EstopKeepAlive.return_value.shutdown.assert_called_once()
    finally:
        release.set()
        setup.cancel()
        await asyncio.gather(setup, return_exceptions=True)
        module.stop()
