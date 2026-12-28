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

from dataclasses import dataclass, field
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from typing import Any

from fastapi.testclient import TestClient
import pytest
from pytest_mock import MockerFixture

from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import global_config
from dimos.core.introspection.module.info import ModuleInfo, ParamInfo, RpcInfo, StreamInfo
from dimos.core.module import PeekNotFound
from dimos.core.run_registry import RunEntry
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.porcelain.dimos import Dimos
from dimos.porcelain.module_handle import RemoteModuleProxy
from dimos.protocol.encode import cbor
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUT, RPCClient
from dimos.utils.testing.domain_process import (
    clean_env,
    make_git_worktrees,
    run_domain_probe,
    sweep_leftover_daemons,
)
from experimental.gateway import launches, live
from experimental.gateway.state import State

SPEAK = {
    "name": "speak",
    "doc": "Say something.",
    "params": [],
    "return_type": "str",
    "skill": True,
}


@dataclass
class Reading:
    ts: float
    speed: float


@dataclass
class FakeDimos:
    """What the gateway uses of a connected `Dimos`: two Speaker instances (namespaced) and a Camera."""

    calls: list[tuple[str, Any]] = field(default_factory=list)
    timeouts: list[float | None] = field(default_factory=list)
    stopped: bool = False

    def list_modules(self) -> list[ModuleInfo]:
        speaker = [
            RpcInfo("start"),
            RpcInfo("speak"),
            RpcInfo(
                "volume",
                params=[
                    ParamInfo("level", "int", kind="POSITIONAL_OR_KEYWORD", annotation=int),
                    ParamInfo("ramp", "float", "0.5", "KEYWORD_ONLY", annotation=float),
                ],
                return_type="bool",
                documentation="Loudness.",
            ),
            RpcInfo("get_config"),
        ]
        return [
            ModuleInfo(
                "robot0/speaker",
                rpcs=speaker,
                instance_name="robot0/speaker",
                key="robot0/speaker",
                class_name="Speaker",
                qualified_path="x.Speaker",
            ),
            ModuleInfo(
                "robot1/speaker",
                rpcs=speaker,
                instance_name="robot1/speaker",
                key="robot1/speaker",
                class_name="Speaker",
                qualified_path="x.Speaker",
            ),
            ModuleInfo(
                "Camera",
                rpcs=[],
                instance_name="Camera",
                key="camera",
                class_name="Camera",
                qualified_path="x.Camera",
                documentation="A camera.",
            ),
        ]

    def list_streams(self) -> list[StreamInfo]:
        return [
            StreamInfo("image", "Image", "Camera", "out", "/image"),
            StreamInfo("odom", "Odometry", "robot0/speaker", "in", "/robot0/odom"),
            StreamInfo("odom", "Odometry", "robot1/speaker", "in", "/robot1/odom"),
        ]

    def get_module(self, name: str) -> Any:
        fake = self

        class Handle:
            def __getattr__(self, rpc: str) -> Any:
                def call(*args: Any, **kwargs: Any) -> Any:
                    fake.calls.append((f"{name}/{rpc}", kwargs))
                    if rpc == "peek_stream":
                        # each robot's own odom: robot0 is at 1.0 m/s, robot1 at 2.0
                        return (
                            Reading(7.0, float(name[5]) + 1)
                            if args[0] == "odom"
                            else PeekNotFound()
                        )
                    if rpc == "get_config":
                        return {"volume": 3, "voice": {"pitch": 1.5}, "lock": object(), "g": {}}
                    if kwargs.get("text") == "explode":
                        raise RuntimeError("speaker on fire")
                    return {"said": kwargs.get("text")}

                def call_with_timeout(timeout: float | None, *args: Any, **kwargs: Any) -> Any:
                    fake.timeouts.append(timeout)
                    return call(*args, **kwargs)

                call.call_with_timeout = call_with_timeout  # type: ignore[attr-defined]
                return call

        return Handle()

    def restart_instance(
        self, name: str, *, reload_source: bool = True, config: dict[str, Any] | None = None
    ) -> None:
        self.calls.append(("restart", name, reload_source, config))

    def unload_instance(self, name: str) -> None:
        self.calls.append(("unload", name))
        if name == "camera":
            raise ValueError("camera is busy")

    def peek_stream(self, name: str, timeout: float) -> Any:
        return Reading(12.5, 1.0) if name == "image" else None

    def stop(self) -> None:
        self.stopped = True


@pytest.fixture
def dimos(state: State, monkeypatch: pytest.MonkeyPatch) -> dict[str, Any]:
    world: dict[str, Any] = {"run": "run-1", "apps": []}

    def connect() -> FakeDimos:
        world["apps"].append(FakeDimos())
        return world["apps"][-1]

    state.live = live.Live(connect, lambda: world["run"])
    monkeypatch.setattr(
        state.scanner,
        "cache",
        lambda: {"modules": {"speaker": {"class": "x.Speaker", "rpcs": [SPEAK]}}},
    )
    return world


def test_instances_carry_their_rpcs_and_streams(client: TestClient, dimos: dict[str, Any]) -> None:
    modules = client.get("/active/modules").json()["modules"]
    assert [module["id"] for module in modules] == ["camera", "robot0:speaker", "robot1:speaker"]
    camera, speaker = modules[0], modules[1]
    assert (camera["class"], camera["catalogId"], camera["namespace"], camera["doc"]) == (
        "Camera",
        "x.Camera",
        None,
        "A camera.",
    )
    assert camera["streams"] == [
        {
            "name": "image",
            "type": "Image",
            "direction": "out",
            "channel": "/image",
            "module": "camera",
        }
    ]
    assert speaker["namespace"] == "robot0"
    # every Module's own RPCs (start) are left out; volume isn't in the scan, so it has no skill flag
    assert [(rpc["name"], rpc["skill"], rpc["doc"]) for rpc in speaker["rpcs"]] == [
        ("speak", True, "Say something."),
        ("volume", None, "Loudness."),
    ]
    assert client.get("/active/modules/robot1:speaker").json()["id"] == "robot1:speaker"
    assert client.get("/active/modules/nope").status_code == 404
    assert [
        rpc["name"] for rpc in client.get("/active/modules/robot0:speaker/rpcs").json()["rpcs"]
    ] == [
        "speak",
        "volume",
    ]
    skills = client.get("/active/skills").json()["skills"]
    assert [(skill["module"], skill["name"]) for skill in skills] == [
        ("robot0:speaker", "speak"),
        ("robot1:speaker", "speak"),
    ]
    assert [stream["module"] for stream in client.get("/active/streams").json()["streams"]] == [
        "camera",
        "robot0:speaker",
        "robot1:speaker",
    ]
    assert (
        client.get("/active/modules/robot0:speaker/streams").json()["streams"][0]["name"] == "odom"
    )


def test_an_rpc_the_scan_never_saw_takes_its_signature_from_the_instance(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    rpcs = client.get("/active/modules/robot0:speaker/rpcs").json()["rpcs"]
    volume = next(rpc for rpc in rpcs if rpc["name"] == "volume")
    assert volume["params"] == [
        {"name": "level", "type": "int", "default": None, "required": True, "choices": None},
        {"name": "ramp", "type": "float", "default": "0.5", "required": False, "choices": None},
    ]
    assert volume["return_type"] == "bool"


def test_an_rpc_is_called_on_one_instance(client: TestClient, dimos: dict[str, Any]) -> None:
    called = client.post(
        "/active/modules/robot1:speaker/rpcs/speak", json={"kwargs": {"text": "hi"}}
    )
    assert called.json() == {"ok": True, "result": {"said": "hi"}, "error": None}
    app = dimos["apps"][-1]
    assert app.calls == [("robot1/speaker/speak", {"text": "hi"})]
    failed = client.post(
        "/active/modules/robot0:speaker/rpcs/speak", json={"kwargs": {"text": "explode"}}
    ).json()
    assert not failed["ok"] and "speaker on fire" in failed["error"]
    assert client.post("/active/modules/robot0:speaker/rpcs/fly").status_code == 404
    assert client.post("/active/modules/nope/rpcs/speak").status_code == 404
    assert len(app.calls) == 2
    # a base-class RPC isn't listed on the module, but is still callable
    assert "start" not in [
        rpc["name"] for rpc in client.get("/active/modules/robot0:speaker").json()["rpcs"]
    ]
    assert client.post("/active/modules/robot0:speaker/rpcs/start").json()["ok"]


def test_an_rpc_call_waits_the_timeout_it_asks_for(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    client.post("/active/modules/robot0:speaker/rpcs/speak", json={"kwargs": {"text": "hi"}})
    client.post(
        "/active/modules/robot0:speaker/rpcs/speak", json={"kwargs": {"text": "hi"}, "timeout": 3}
    )
    assert dimos["apps"][-1].timeouts == [None, 3.0]


def test_an_rpc_called_in_cbor_answers_in_cbor_with_messages_as_messages(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    def post(id: str, name: str, request: Any) -> Any:
        answer = client.post(
            f"/active/modules/{id}/rpcs/{name}",
            content=cbor.encode(request),
            headers={"content-type": "application/cbor"},
        )
        assert answer.headers["content-type"] == "application/cbor"
        return cbor.decode(answer.content)

    point = Vector3(1.0, 2.0, 3.0)
    said = post("robot1:speaker", "speak", {"kwargs": {"text": point}, "timeout": 3})
    assert said["error"] is None
    assert isinstance(said["result"]["said"], Vector3) and said["result"]["said"] == point
    assert dimos["apps"][-1].timeouts == [3.0]
    failed = post("robot0:speaker", "speak", {"kwargs": {"text": "explode"}})
    assert failed["result"] is None
    assert failed["error"]["type_name"] == "RuntimeError"
    assert failed["error"]["args"] == ("speaker on fire",)
    assert "speaker on fire" in failed["error"]["traceback"]
    bad = client.post(
        "/active/modules/robot0:speaker/rpcs/speak",
        content=b"not cbor",
        headers={"content-type": "application/cbor"},
    )
    assert bad.status_code == 400


def test_restart_and_stop_go_by_instance_not_class(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    assert client.post("/active/modules/robot0:speaker/restart").json() == {
        "ok": True,
        "error": None,
    }
    # a new config takes effect on a restart of that one robot's instance
    assert client.post(
        "/active/modules/robot1:speaker/restart",
        json={"config": {"volume": 3}, "reloadSource": False},
    ).json() == {"ok": True, "error": None}
    assert client.post("/active/modules/nope/restart").status_code == 404
    assert client.post("/active/modules/robot1:speaker/stop").json() == {"ok": True, "error": None}
    busy = client.post("/active/modules/camera/stop").json()
    assert not busy["ok"] and "camera is busy" in busy["error"]
    assert client.post("/active/modules/nope/stop").status_code == 404
    calls = [call for call in dimos["apps"][-1].calls if call[0] in ("restart", "unload")]
    assert calls == [
        ("restart", "robot0/speaker", True, None),
        ("restart", "robot1/speaker", False, {"volume": 3}),
        ("unload", "robot1/speaker"),
        ("unload", "camera"),
    ]


def test_a_named_module_is_restarted_and_stopped_by_its_exact_key(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    # A module named "FrontCam" keeps its case as its key; a lowercased "frontcam" would name nothing.
    front = ModuleInfo(
        "FrontCam",
        rpcs=[],
        instance_name="FrontCam",
        key="FrontCam",
        class_name="Camera",
        qualified_path="x.Camera",
    )
    listed = FakeDimos.list_modules
    monkeypatch.setattr(FakeDimos, "list_modules", lambda self: [*listed(self), front])

    assert client.post("/active/modules/FrontCam/restart").json() == {"ok": True, "error": None}
    assert client.post("/active/modules/FrontCam/stop").json() == {"ok": True, "error": None}
    assert client.post("/active/modules/frontcam/stop").status_code == 404
    calls = [call for call in dimos["apps"][-1].calls if call[0] in ("restart", "unload")]
    assert calls == [("restart", "FrontCam", True, None), ("unload", "FrontCam")]


def test_modules_deployed_or_removed_are_an_event(dimos: dict[str, Any]) -> None:
    import asyncio
    import json

    from experimental.gateway import events

    sent: list[dict[str, Any]] = []
    bus = events.Bus("ns", lambda key, data: sent.append({"key": key, **json.loads(data)}))
    listings = iter([{"a", "b"}, {"a", "b"}, {"a", "c"}, set()])

    async def run() -> None:
        task = asyncio.create_task(events.watch_modules(bus, lambda: next(listings), check_s=0.001))
        while len(sent) < 2:
            await asyncio.sleep(0.001)
        task.cancel()

    asyncio.run(run())
    assert sent == [
        {"key": "ns/dimos/events/modules", "type": "modules", "added": ["c"], "removed": ["b"]},
        {"key": "ns/dimos/events/modules", "type": "modules", "added": [], "removed": ["a", "c"]},
    ]


def test_module_ids_are_the_running_instances(client: TestClient, dimos: dict[str, Any]) -> None:
    state = client.app.state.gateway  # type: ignore[attr-defined]
    assert state.live.module_ids() == {"robot0:speaker", "robot1:speaker", "camera"}
    dimos["run"] = None
    assert state.live.module_ids() == set()


def test_peek_returns_one_message(client: TestClient, dimos: dict[str, Any]) -> None:
    assert client.get("/active/streams/image/peek").json() == {
        "name": "image",
        "type": "Image",
        "value": {"ts": 12.5, "speed": 1.0},
        "ts": 12.5,
    }
    assert client.get("/active/streams/odom/peek?timeout=0.1").status_code == 504
    assert client.get("/active/streams/nope/peek").status_code == 404


def test_peek_by_module_id_reads_that_robots_stream(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    speeds = [
        client.get(f"/active/modules/{robot}:speaker/streams/odom/peek").json()["value"]["speed"]
        for robot in ("robot0", "robot1")
    ]
    assert speeds == [1.0, 2.0]
    assert dimos["apps"][-1].calls[-1] == ("robot1/speaker/peek_stream", {})
    assert client.get("/active/modules/camera/streams/odom/peek").status_code == 404
    assert client.get("/active/modules/nope/streams/odom/peek").status_code == 404


class Unreachable(RPCClient):
    """An RPC bus where no module ever answers (the run's modules are dead)."""

    rpc_timeouts: dict[str, float] = {}
    default_rpc_timeout = DEFAULT_RPC_TIMEOUT

    def call(self, name: str, arguments: Any, cb: Any) -> Any:
        return lambda: None


class UnreachableSource:
    def list_module_names(self, timeout: float | None = None) -> list[str]:
        return ["Camera", "robot0/speaker"]

    def get_module(self, name: str) -> Any:
        return RemoteModuleProxy(Unreachable(), name, {"peek_stream"})

    def close(self) -> None:
        pass


def test_a_peek_of_unreachable_modules_ends_at_its_timeout(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    porcelain = Dimos()
    porcelain._source = UnreachableSource()  # type: ignore[assignment]
    monkeypatch.setattr(FakeDimos, "peek_stream", lambda _, *args: porcelain.peek_stream(*args))
    started = time.monotonic()
    assert client.get("/active/streams/image/peek?timeout=0.2").status_code == 504
    assert time.monotonic() - started < 2


class SilentCoordinator(UnreachableSource):
    """A coordinator that never answers which modules are running."""

    def list_module_names(self, timeout: float | None = None) -> list[str]:
        raise TimeoutError


def test_a_peek_ends_at_its_timeout_when_the_coordinator_is_silent(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    porcelain = Dimos()
    porcelain._source = SilentCoordinator()  # type: ignore[assignment]
    monkeypatch.setattr(FakeDimos, "peek_stream", lambda _, *args: porcelain.peek_stream(*args))
    assert client.get("/active/streams/image/peek?timeout=0.2").status_code == 504


def test_a_stream_already_being_peeked_is_busy(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    entered, release = threading.Event(), threading.Event()

    def hang(_: FakeDimos, name: str, timeout: float) -> None:
        entered.set()
        release.wait(timeout)

    monkeypatch.setattr(FakeDimos, "peek_stream", hang)
    first = threading.Thread(target=client.get, args=("/active/streams/image/peek?timeout=5",))
    first.start()
    try:
        assert entered.wait(5)
        started = time.monotonic()
        assert client.get("/active/streams/image/peek?timeout=5").status_code == 409
        assert client.get("/active").status_code == 200
        assert time.monotonic() - started < 2
    finally:
        release.set()
        first.join()
    assert client.get("/active/streams/odom/peek?timeout=0.1").status_code == 504


def test_one_connection_kept_until_the_run_changes(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    client.get("/active/modules")
    client.get("/active/streams")
    assert len(dimos["apps"]) == 1
    dimos["run"] = "run-2"
    client.get("/active/modules")
    assert len(dimos["apps"]) == 2 and dimos["apps"][0].stopped
    dimos["run"] = None
    for path in ("/active/modules", "/active/streams", "/active/skills", "/active/modules/camera"):
        assert client.get(path).status_code == 409, path
    assert client.post("/active/modules/camera/rpcs/x").status_code == 409
    assert dimos["apps"][1].stopped


def test_instance_ids_are_the_coordinators_keys() -> None:
    assert live.instance_id("robot0/go2connection") == "robot0:go2connection"
    assert live.instance_id("fleet/robot0/go2connection") == "fleet:robot0:go2connection"
    assert live.instance_id("GO2Connection") == "go2connection"
    # The key the coordinator reports wins over the rebuild, so a named module keeps its case.
    named = ModuleInfo("FrontCam", instance_name="FrontCam", key="FrontCam")
    assert live.module_id_of(named) == "FrontCam"
    old = ModuleInfo("GO2Connection", instance_name="GO2Connection")
    assert live.module_id_of(old) == "go2connection"


def _terminal_entry(**fields: Any) -> RunEntry:
    return RunEntry(
        run_id="20260101-120000-demo",
        pid=os.getpid(),
        blueprint="demo",
        started_at="2026-01-01T12:00:00+00:00",
        log_dir="/tmp",
        **fields,
    )


def _check_transport_sources() -> None:
    launches._save(
        {
            "blueprint": "demo",
            "started_at": "2026-01-01T11:00:00Z",
            "pid": 999_999_999,
            "config": {"global": {"transport": "lcm"}, "modules": {}},
        }
    )
    assert live.run_transport(_terminal_entry()) is None
    assert live.run_transport(_terminal_entry(config_overrides={"transport": "lcm"})) == "lcm"
    for args in (["run", "demo", "--transport", "lcm"], ["--transport=lcm", "run", "demo"]):
        assert live.run_transport(_terminal_entry(original_argv=["dimos", *args])) == "lcm"


def test_active_runs_transport_ignores_stopped_launch(tmp_path: Path) -> None:
    run_domain_probe(_check_transport_sources, cwd=tmp_path)


def test_gateway_selects_recorded_domain_and_legacy_overrides() -> None:
    for domain in ("other-worktree-1234abcd", ""):
        assert live.run_domain_id(_terminal_entry(domain_id=domain)) == domain
    assert (
        live.run_domain_id(_terminal_entry(config_overrides={"domain_id": "override-domain"}))
        == "override-domain"
    )
    assert (
        live.run_domain_id(
            _terminal_entry(original_argv=["dimos", "--domain-id", "flag-domain", "run", "demo"])
        )
        == "flag-domain"
    )
    assert (
        live.run_domain_id(
            _terminal_entry(original_argv=["dimos", "--zenoh-domain=legacy-flag", "run", "demo"])
        )
        == "legacy-flag"
    )


def test_config_leaves_out_infrastructure_and_marks_unencodable_readonly(
    client: TestClient, dimos: dict[str, Any]
) -> None:
    answer = client.get("/active/modules/robot0:speaker/config")
    assert answer.status_code == 200
    config = answer.json()
    assert config["readonly"] == ["lock"]
    assert config["config"]["volume"] == 3 and config["config"]["voice"] == {"pitch": 1.5}
    assert config["config"]["lock"].startswith("<object object")
    assert "g" not in config["config"]
    assert dimos["apps"][-1].calls == [("robot0/speaker/get_config", {})]


def test_config_is_404_without_a_get_config_rpc(client: TestClient, dimos: dict[str, Any]) -> None:
    answer = client.get("/active/modules/camera/config")
    assert answer.status_code == 404 and "get_config" in answer.json()["error"]
    assert client.get("/active/modules/nope/config").status_code == 404


def test_config_marks_reprd_and_secret_fields_readonly(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    from collections.abc import Callable

    from pydantic import BaseModel

    class SpeakerConfig(BaseModel):
        volume: int = 3
        voice: dict[str, float] = {}
        lock: Callable[[], None] | None = None
        api_key: str = ""

    # get_config sends a field JSON can't carry as its repr, so only the field's type says it isn't a string
    monkeypatch.setattr(live, "config_fields", lambda _path: dict(SpeakerConfig.model_fields))
    config = client.get("/active/modules/robot0:speaker/config").json()
    assert config["readonly"] == ["lock"]
    monkeypatch.setattr(
        FakeDimos,
        "get_module",
        lambda self, name: type(
            "H", (), {"get_config": lambda _s: {"volume": 3, "api_key": "sk-1", "lock": "<f>"}}
        )(),
    )
    config = client.get("/active/modules/robot0:speaker/config").json()
    assert config["config"]["api_key"] == "•••" and sorted(config["readonly"]) == [
        "api_key",
        "lock",
    ]


def test_config_hides_a_nested_secret_of_a_class_the_gateway_cannot_import(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    # x.Speaker is not importable, like a module of a package the gateway runs without: only the value is known
    values = {"volume": 3, "auth": {"token": "t-1", "region": "eu"}}
    monkeypatch.setattr(
        FakeDimos,
        "get_module",
        lambda self, name: type("H", (), {"get_config": lambda _s: values})(),
    )
    config = client.get("/active/modules/robot0:speaker/config").json()
    assert config == {"config": {"volume": 3, "auth": "•••"}, "readonly": ["auth"]}


def test_a_module_the_gateway_cannot_import_describes_its_own_rpcs(
    client: TestClient, dimos: dict[str, Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    # the coordinator gives the names, and the parameters come from the class when it can be imported
    names = [RpcInfo("set_light"), RpcInfo("get_rpc_signatures")]
    level = ParamInfo("level", "int", kind="POSITIONAL_OR_KEYWORD", annotation=int)
    asked: list[str] = []

    def get_module(self: FakeDimos, name: str) -> Any:
        asked.append(name)
        described = [RpcInfo("set_light", params=[level]), RpcInfo("get_rpc_signatures")]
        return type("H", (), {"get_rpc_signatures": lambda _s: described})()

    go2 = ModuleInfo(
        "go2", rpcs=names, instance_name="go2", class_name="Go2", qualified_path="absent.Go2"
    )
    monkeypatch.setattr(FakeDimos, "list_modules", lambda self: [go2])
    monkeypatch.setattr(FakeDimos, "get_module", get_module)
    for _ in range(2):
        (rpc,) = client.get("/active/modules/go2/rpcs").json()["rpcs"]
        assert (rpc["name"], [param["name"] for param in rpc["params"]]) == ("set_light", ["level"])
    assert asked == ["go2"]


@pytest.mark.parametrize("change", ["restart", "reconnect"])
def test_signature_fetch_that_finishes_after_a_reset_is_not_cached(
    state: State, dimos: dict[str, Any], mocker: MockerFixture, change: str
) -> None:
    instance = ModuleInfo(
        "lamp",
        instance_name="lamp",
        qualified_path="absent.Lamp",
        rpcs=[RpcInfo("get_rpc_signatures")],
    )
    mocker.patch.object(FakeDimos, "list_modules", return_value=[instance])
    handle = mocker.Mock()
    mocker.patch.object(FakeDimos, "get_module", return_value=handle)

    def describe() -> list[RpcInfo]:
        # Finish the old fetch only after the new instance is in place.
        handle.get_rpc_signatures.side_effect = None
        handle.get_rpc_signatures.return_value = [RpcInfo("new_rpc")]
        if change == "restart":
            assert state.live.restart("lamp")["ok"]
        else:
            dimos["run"] = "run-2"
            state.live.app()
        return [RpcInfo("old_rpc")]

    handle.get_rpc_signatures.side_effect = describe
    state.live.modules(None)
    assert [rpc["name"] for rpc in state.live.module(None, "lamp")["rpcs"]] == ["new_rpc"]


def _gateway_modules() -> tuple[str, list[str]]:
    app = live.connect_dimos()
    try:
        return global_config.domain_id, [module.class_name for module in app.list_modules()]
    finally:
        app.stop()


def test_desktop_gateway_connects_to_live_run_from_another_directory(tmp_path: Path) -> None:
    """`experimental.gateway.live.connect_dimos()` attaches using the active run's domain_id."""
    repo_a, _sub_a, _worktree_b, outside = make_git_worktrees(tmp_path)
    domain_a = default_domain_id(repo_a)
    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"
    base_env = clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
        },
        strip={"MCPSERVER__PORT"},
    )

    run_log = tmp_path / "gateway_daemon.log"
    try:
        with run_log.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "demo-mcp-stress-test",
                    "--daemon",
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                cwd=repo_a,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        assert res.returncode == 0, run_log.read_text()

        domain, names = run_domain_probe(
            _gateway_modules, cwd=outside, env=base_env | {"DIMOS_TRANSPORT": "lcm"}
        )
        assert domain == domain_a
        assert "StressTestModule" in names
    finally:
        sweep_leftover_daemons(state_dir)
