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

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Protocol

from dimos.agents.harness.runtime.load import load
from dimos.agents.mcp.spec import McpServerSpec
from dimos.agents.subcommands.agent import _node_environment
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.transport import LCMTransport
from dimos.msgs.std_msgs.String import String
from dimos.porcelain.dimos import Dimos
from dimos.protocol.service.lcmservice import LCMConfig
from dimos.spec.utils import Spec


class DomainProbeSpec(Spec, Protocol):
    def identify(self) -> str: ...
    def emit(self, token: str) -> str: ...


class SampleReceiverSpec(Spec, Protocol):
    def received(self) -> list[str]: ...


class IsolatedProbeSpec(Spec, Protocol):
    def settings(self) -> list[str]: ...


def report(value: Any) -> None:
    print("DOMAIN_E2E " + json.dumps(value), flush=True)


def main(action: str, *args: str) -> None:
    if action == "load":
        report(load().to_json())
        return
    if action == "launcher-url":
        report(_node_environment()["DIMOS_MCP_URL"])
        return
    if action == "coordinator":
        client = CoordinatorRPC.connect(timeout=3)
        try:
            value = client.call(args[0], rpc_timeout=3)
            if args[0] == "list_modules":
                value = [row.class_name for row in value]
            report(value)
        finally:
            client.stop()
        return

    if action == "lcm":
        transport: LCMTransport[String] = LCMTransport("/domain_sample", String)
        message = String(args[0])
        address = LCMConfig().url
        transport.start()
        try:
            report(address)
            if len(args) > 1:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline and not Path(args[1]).exists():
                    transport.publish(message)
                    time.sleep(0.1)
        finally:
            transport.stop()
        return

    app = Dimos.connect(timeout=3)
    try:
        if action == "served-url":
            report(app.find_module_by_spec(McpServerSpec).mcp_url())
        elif action == "inspect":
            report(
                {
                    "robot": app.find_module_by_spec(DomainProbeSpec).identify(),
                    "modules": [module.name for module in app.list_modules()],
                    "streams": [[stream.name, stream.channel] for stream in app.list_streams()],
                }
            )
        elif action == "listen":
            output = app.DomainProbe.get_stream("samples")
            subscription = output.subscribe(lambda sample: report(sample.data))
            try:
                report("ready")
                sys.stdin.readline()
            finally:
                subscription()
        elif action == "emit":
            report(app.find_module_by_spec(DomainProbeSpec).emit(args[0]))
        elif action == "received":
            receiver = app.find_module_by_spec(SampleReceiverSpec, instance_name=args[0])
            report(receiver.received())
        elif action == "isolated":
            report(app.find_module_by_spec(IsolatedProbeSpec).settings())
        else:
            raise ValueError(action)
    finally:
        app.stop()


if __name__ == "__main__":
    try:
        main(*sys.argv[1:])
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        sys.exit(os.EX_UNAVAILABLE)
