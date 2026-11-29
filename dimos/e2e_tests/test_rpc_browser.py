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

"""Web SDK calls through a local relay and bridge to a coordinator-owned worker."""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack
from pathlib import Path
import threading
import time
from typing import TYPE_CHECKING, Any

import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.web.cockpit import Channel, Rpc, cockpit
from dimos.web.lcm_codec import export_schema, schema_class_for
from dimos.web.relay_bridge.relay_process import RelayProcess
from experimental.gateway.msgs import bundle_js, generate_ts

if TYPE_CHECKING:
    from playwright.sync_api import Page

pytestmark = pytest.mark.web_browser


class Inspector(Module):
    odom: Out[PoseStamped]

    def __init__(self, **kwargs: Any) -> None:
        self.calls = 0
        self.release = threading.Event()
        super().__init__(**kwargs)

    @rpc
    def plan_to(self, x: float, y: float) -> list[list[float]]:
        return [[x, y]]

    @rpc
    def cancel(self) -> None:
        self.release.set()

    @rpc
    def slow(self) -> int:
        self.calls += 1
        deadline = time.monotonic() + 10
        while not self.release.wait(0.05):
            self.odom.publish(PoseStamped())
            if time.monotonic() >= deadline:
                raise RuntimeError("cancel did not reach worker")
        return self.calls

    @rpc
    def inspect(self, sample: Odometry, scale: float = 1) -> list[float]:
        self.calls += 1
        return [scale * sample.x, sample.ts]

    @rpc
    def inspect_path(self, path: JointTrajectory) -> list[str]:
        return path.joint_names

    @rpc
    def fail(self) -> None:
        raise TypeError("internal failure")

    @rpc
    def invalid_result(self, kind: str) -> Any:
        if kind == "precision":
            return 2**53
        if kind == "size":
            return "x" * 32769
        return threading.Lock()

    @rpc
    def count(self) -> int:
        return self.calls


@pytest.fixture(params=["spawned", "separate"])
def rpc_stack(tmp_path: Path, request: pytest.FixtureRequest) -> Iterator[str]:
    schema = export_schema(schema_class_for(Odometry))
    (tmp_path / "msgs.js").write_text(bundle_js(generate_ts({schema["type"]: schema}, {})))
    (tmp_path / "index.html").write_text("<title>RPC test</title>")
    bridge = cockpit(
        channels=[Channel("odom", PoseStamped, encoding="pose.json.v1")],
        rpcs=[Rpc(Inspector.plan_to), Rpc(Inspector.cancel), Rpc(Inspector.inspect)],
    )
    atom = bridge.blueprints[0]
    with ExitStack() as cleanup:
        if request.param == "separate":
            relay = cleanup.enter_context(RelayProcess(serve_dir=tmp_path))
            options = {"relay_url": relay.open_url}
        else:
            options = {"serve_dir": str(tmp_path), "local_port": 0}
        stack = autoconnect(
            Inspector.blueprint(),
            atom.module.blueprint(
                **atom.kwargs, **options, robot_id="rpc-test", open_browser=False, rpc_local=True
            ),
        ).global_config(n_workers=1, viewer="none", serve_coordinator_rpc=False)
        coordinator = ModuleCoordinator.build(stack)
        cleanup.callback(coordinator.stop)
        yield coordinator.get_instance(atom.module).relay_endpoint()["url"]


def test_sdk_calls_worker_with_json_and_message_arguments(
    rpc_stack: str, chromium_page: Page
) -> None:
    chromium_page.goto(rpc_stack)
    result = chromium_page.evaluate(
        """async (path) => {
      const {connect} = await import('/sdk.js');
      const {nav_msgs} = await import('/msgs.js');
      const s = connect({url:location.origin});
      try {
        await s.watch('rpc-test');
        const call = (name,args) => s.call('Inspector.'+name,args);
        const fields = {header:{stamp:{sec:4,nsec:500000000}},pose:{pose:{position:{x:1.5},orientation:{w:1}}}};
        const bytes = nav_msgs.Odometry.encode(fields);
        const padded = new Uint8Array(bytes.length + 4);
        padded.set(bytes,2);
        const values = await Promise.all([
          call('plan_to',{x:1.5,y:-0.2}),
          call('inspect',{sample: padded.subarray(2,-2),scale:2}),
          call('inspect',{sample:fields}),
          call('inspect_path',{path:Uint8Array.from(path)}),
        ]);
        const errors = [];
        for(const [name,args] of [['fail',{}],['inspect',{sample:new Uint8Array(8)}],['inspect',{sample:{pose:{typo:0}}}]]) {
          try { await call(name,args); } catch(e) {errors.push([e.code,e.outcome]);}
        }
        for (const kind of ['precision', 'size', 'encoding']) {
          try { await call('invalid_result', {kind}); } catch(e) {errors.push([e.code,e.outcome]);}
        }
        const received = new Promise(resolve => {
          const unsubscribe = s.subscribe('odom', frame => {
            if (frame.slot) { unsubscribe(); resolve(); }
          });
        });
        const slow = call('slow');
        await received;
        const cancelled = await call('cancel');
        return [values, errors, await slow, cancelled, await call('count')];
      } finally {s.close();}
    }""",
        list(JointTrajectory(joint_names=["joint1"]).lcm_encode()),
    )
    assert result == [
        [[[1.5, -0.2]], [3, 4.5], [1.5, 4.5], ["joint1"]],
        [
            ["rpc_exception", "failed"],
            ["rpc_invalid_args", "rejected"],
            ["rpc_invalid_args", "rejected"],
            *([["rpc_invalid_result", "failed"]] * 3),
        ],
        3,
        None,
        3,
    ]


def test_disconnect_during_execution_leaves_one_invocation(
    rpc_stack: str, chromium_page: Page
) -> None:
    chromium_page.goto(rpc_stack)
    result = chromium_page.evaluate(
        """async () => {
          const {connect} = await import('/sdk.js');
          const open = async () => {
            const s = connect({url:location.origin});
            await s.watch('rpc-test');
            return s;
          };
          const first = await open(), second = await open();
          try {
            const started = new Promise(resolve => {
              second.subscribe('odom', snapshot => { if (snapshot.slot) resolve(); });
            });
            const outcome = first.call('Inspector.slow').catch(e => e.outcome);
            await started;
            first.close();
            await second.call('Inspector.cancel');
            return [await outcome, await second.call('Inspector.count')];
          } finally {first.close(); second.close();}
        }"""
    )
    assert result == ["unknown", 1]
