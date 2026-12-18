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

"""Run directly with the checkout's Python interpreter for a standalone acceptance run."""

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
import socket
import sys
from sysconfig import get_path
import time
from typing import Any
import unittest
from urllib.parse import parse_qs, urlparse
from uuid import uuid4

import lcm
import pexpect
import pytest
import zenoh

from dimos.e2e_tests.domain_isolation.domain_lab import (
    CLI,
    HERE,
    PYTHON,
    DomainLab,
    diagnostic,
    eventually,
    free_endpoint,
    records,
    terminal,
    zenoh_session,
)
from dimos.msgs.std_msgs.String import String
from dimos.protocol.service.zenoh_wire import LOOPBACK_INTERFACE

pytestmark = [pytest.mark.self_hosted, pytest.mark.self_hosted_large]

ROBOT_A = "bench.A-1_2"
ROBOT_B = "c14e8722f3ef4ee6a984d1ab1e7493f1"


class ConfigTests(DomainLab):
    def test_aliases_and_transport(self) -> None:
        for env, flags in [
            ({"DIMOS_DOMAIN_ID": ROBOT_A}, []),
            ({"ZENOH_DOMAIN": ROBOT_A}, []),
            ({}, ["--zenoh-domain", ROBOT_A]),
            ({"DIMOS_DOMAIN_ID": "other"}, ["--domain-id", ROBOT_A]),
        ]:
            with self.subTest(env=env, flags=flags):
                cfg = self.config(self.alpha, env=env | {"DIMOS_TRANSPORT": "lcm"}, flags=flags)
                self.assertEqual(cfg["domain_id"], ROBOT_A)
                self.assertEqual(cfg["transport"], "lcm")

    def test_generated_ids_are_stable_distinct_and_key_safe(self) -> None:
        names = ["bay @ (1) 設備", "bay @ [1] 設備"]
        domains = []
        for name in names:
            directory = self.root / name
            directory.mkdir()
            first = self.config(directory)["domain_id"]
            self.assertEqual(first, self.config(directory)["domain_id"])
            self.assertRegex(first, r"^[A-Za-z0-9_.-]+$")
            domains.append(first)
        self.assertNotEqual(*domains)
        for parent in (self.alpha, self.beta):
            (parent / "same-name").mkdir()
        self.assertNotEqual(
            self.config(self.alpha / "same-name")["domain_id"],
            self.config(self.beta / "same-name")["domain_id"],
        )


class ExplicitPair(DomainLab):
    shell_domains = ((ROBOT_A, "alpha"), (ROBOT_B, "beta"))

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.alpha_env = {"DIMOS_DOMAIN_ID": ROBOT_A}
        cls.beta_env = {"ZENOH_DOMAIN": ROBOT_B}
        cls.first = cls.stack(
            "alpha",
            cls.alpha,
            env=cls.alpha_env,
            extra=["episode-monitor-module", "--task", "alpha-episode-marker"],
        )
        cls.ready(cls.first, "inspect", env=cls.alpha_env)
        cls.second = cls.stack(
            "beta",
            cls.alpha,
            flags=["--zenoh-domain", ROBOT_B],
            extra=["episode-monitor-module", "--task", "beta-episode-marker"],
        )
        cls.ready(cls.second, "inspect", env=cls.beta_env)

    def test_sdk_module_calls_and_stream_inventory(self) -> None:
        for name, domain, foreign in [
            ("alpha", self.alpha_env, "beta"),
            ("beta", self.beta_env, "alpha"),
            ("alpha", {"G__DIMOS_DOMAIN_ID": ROBOT_A}, "beta"),
            ("beta", {"g__zenoh-domain": ROBOT_B}, "alpha"),
        ]:
            with self.subTest(robot=name, environment=domain):
                snapshot = self.client("inspect", cwd=self.beta, env=domain)
                self.assertEqual(snapshot["robot"], name)
                self.assertIn(name.title() + "Only", snapshot["modules"])
                self.assertNotIn(foreign.title() + "Only", snapshot["modules"])
                streams = dict(snapshot["streams"])
                self.assertIn(name + "_only", streams)
                self.assertNotIn(foreign + "_only", streams)

    def test_coordinator_and_wire_keys(self) -> None:
        for env, domain, marker in [
            (self.alpha_env, ROBOT_A, "AlphaOnly"),
            (self.beta_env, ROBOT_B, "BetaOnly"),
        ]:
            result = self.client("coordinator", "list_modules", env=env)
            self.assertIn(marker, result)
            with self.router.declare_querier(
                f"dimos-domains/{domain}/rpc/Coordinator/ping"
            ) as querier:
                eventually(lambda: self.assertTrue(querier.matching_status.matching))
        for prefix in ("dimos", "dimos-domains/unoccupied"):
            with self.router.declare_querier(f"{prefix}/rpc/Coordinator/ping") as querier:
                self.assertFalse(querier.matching_status.matching)
        for domain in ("unoccupied", ""):
            with self.subTest(domain=domain):
                result = self.execute(
                    [PYTHON, str(HERE / "domain_client.py"), "coordinator", "list_modules"],
                    env={"DIMOS_DOMAIN_ID": domain},
                    check=False,
                )
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("Coordinator did not respond", result.stdout)

    def test_discovered_stream_delivers_only_its_own_domain(self) -> None:
        clients = []
        for env in (self.alpha_env, self.beta_env):
            listener = self.child([PYTHON, str(HERE / "domain_client.py"), "listen"], env=env)
            self.addCleanup(listener.close)
            clients.append(listener)
        for listener in clients:
            eventually(
                lambda listener=listener: self.assertIn(
                    "ready", records(listener.output()), diagnostic(listener.output())
                )
            )
        observed = []
        token = uuid4().hex
        with self.router.declare_subscriber(
            "**/samples/**", lambda sample: observed.append(str(sample.key_expr))
        ):
            for _ in range(2):
                for env in (self.alpha_env, self.beta_env):
                    self.client("emit", token, env=env)
        for index, (robot, foreign, domain) in enumerate(
            [("alpha", "beta", ROBOT_A), ("beta", "alpha", ROBOT_B)]
        ):
            listener = clients[index]
            eventually(
                lambda listener=listener, robot=robot: self.assertIn(
                    f"{robot}:{token}", records(listener.output())
                )
            )
            self.assertNotIn(f"{foreign}:{token}", records(listener.output()))
            self.assertTrue(
                any(key.startswith(f"dimos-domains/{domain}/") for key in observed), observed
            )

    def test_shell_flag(self) -> None:
        for domain, marker in self.shell_domains:
            self.assertEqual(self.shell_robot(self.root, ["--zenoh-domain", domain]), marker)

    def check_frontend(self, command: list[str], marker: str, method: str) -> None:
        seen = []
        with (
            self.router.declare_queryable(
                "**/rpc/**", lambda query: seen.append(str(query.key_expr))
            ),
            terminal(
                [CLI, "--zenoh-domain", ROBOT_B, *command],
                self.root,
                self.env | {"TERM": "xterm-256color"},
            ) as app,
        ):
            app.expect_exact(marker)
            if command[0] == "imitation":
                app.send("q")
            app.expect(pexpect.EOF)
        expected = f"dimos-domains/{ROBOT_B}/rpc/"
        self.assertIn(expected + "Coordinator/list_modules", seen)
        self.assertTrue(any(key.endswith(method) for key in seen), seen)
        self.assertTrue(all(key.startswith(expected) for key in seen), seen)

    def test_g1_status_routes_to_selected_coordinator(self) -> None:
        self.check_frontend(
            ["hardware", "g1", "status"], "beta-status", "/ControlCoordinator/task_invoke"
        )

    def test_imitation_control_routes_to_selected_coordinator(self) -> None:
        self.check_frontend(
            ["imitation", "control"], "beta-episode-marker", "/EpisodeMonitorModule/get_status"
        )


class WorktreeTests(DomainLab):
    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        cls.first = cls.stack("alpha", cls.alpha)
        cls.ready(cls.first, "inspect", cwd=cls.alpha)
        cls.second = cls.stack("beta", cls.beta)
        cls.ready(cls.second, "inspect", cwd=cls.beta)

    def test_default_shell_and_sdk_from_both_worktrees(self) -> None:
        for cwd, robot in [(self.alpha, "alpha"), (self.beta, "beta")]:
            self.assertEqual(self.shell_robot(cwd), robot)
            self.assertEqual(self.client("inspect", cwd=cwd)["robot"], robot)

    def test_default_topic_send_and_echo(self) -> None:
        listeners = [
            self.child([CLI, "topic", "echo", "samples", "String"], cwd=cwd)
            for cwd in (self.alpha, self.beta)
        ]
        for listener in listeners:
            self.addCleanup(listener.close)
        tokens = [uuid4().hex, uuid4().hex]
        emitted = [uuid4().hex, uuid4().hex]

        def exchange() -> None:
            for cwd, token, marker in zip((self.alpha, self.beta), tokens, emitted, strict=True):
                self.client("emit", marker, cwd=cwd)
                self.execute([CLI, "topic", "send", "samples", f"String({token!r})"], cwd=cwd)
            for listener, marker in zip(listeners, emitted, strict=True):
                listener.check_running()
                self.assertIn(marker, listener.output())

        eventually(exchange)
        for idx, (cwd, module) in enumerate([(self.alpha, "AlphaOnly"), (self.beta, "BetaOnly")]):
            received = self.client("received", module, cwd=cwd)
            self.assertIn(tokens[idx], received)
            self.assertNotIn(tokens[1 - idx], received)
            self.assertNotIn(emitted[1 - idx], listeners[idx].output())


class ShutdownTests(DomainLab):
    def test_empty_domain_and_targeted_shutdown(self) -> None:
        first = self.stack("alpha", self.alpha)
        self.ready(first, "inspect", cwd=self.alpha)
        wrong = self.execute(
            [PYTHON, str(HERE / "domain_client.py"), "coordinator", "shutdown"],
            cwd=self.beta,
            check=False,
        )
        self.assertNotEqual(wrong.returncode, 0)
        self.assertRegex(wrong.stdout.lower(), r"timed out|timeout|no coordinator|connect")
        self.assertEqual(self.client("inspect", cwd=self.alpha)["robot"], "alpha")
        second = self.stack("beta", self.beta)
        self.ready(second, "inspect", cwd=self.beta)
        self.client("coordinator", "shutdown", cwd=self.beta)
        second.process.wait(timeout=15)
        first.check_running()
        self.assertEqual(self.client("inspect", cwd=self.alpha)["robot"], "alpha")


class ScoutingTests(DomainLab):
    def test_scouted_peers_share_a_fabric_and_keep_separate_coordinators(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            address = f"224.0.0.224:{sock.getsockname()[1]}"
        env = {
            "ZENOH_MODE": "peer",
            "ZENOH_CONNECT": "",
            "ZENOH_SCOUTING": "1",
            "ZENOH_INTERFACE": LOOPBACK_INTERFACE,
            "ZENOH_MULTICAST": "1",
            "ZENOH_SCOUT_ADDR": address,
        }
        options = zenoh.Config()
        options.insert_json5("mode", '"peer"')
        options.insert_json5("listen/endpoints", '["tcp/127.0.0.1:0"]')
        options.insert_json5("scouting/multicast/enabled", "true")
        options.insert_json5("scouting/multicast/interface", json.dumps(LOOPBACK_INTERFACE))
        options.insert_json5("scouting/multicast/address", json.dumps(address))
        with zenoh.open(options) as observer:
            for name, cwd in [("alpha", self.alpha), ("beta", self.beta)]:
                server = self.stack(name, cwd, env=env)
                self.ready(server, "inspect", cwd=cwd, env=env)
            for name, cwd in [("alpha", self.alpha), ("beta", self.beta)]:
                self.assertEqual(self.client("inspect", cwd=cwd, env=env)["robot"], name)
                domain = self.config(cwd, env=env)["domain_id"]
                with observer.declare_querier(
                    f"dimos-domains/{domain}/rpc/Coordinator/ping"
                ) as querier:
                    eventually(lambda: self.assertTrue(querier.matching_status.matching))


class HostTests(DomainLab):
    def test_host_visible_in_default_namespace_from_two_domains(self) -> None:
        endpoint = free_endpoint()
        host = self.child(
            [CLI, "host", "start", "--foreground"],
            env={
                "HOST__NAME": "domain-fixture-host",
                "HOST__LISTEN": endpoint,
                "HOST__AUTODISCOVERY": "0",
                "DIMOS_DOMAIN_ID": ROBOT_A,
            },
        )

        def describe(domain: str) -> dict[str, Any]:
            host.check_running()
            output = self.execute(
                [CLI, "host", "describe", "domain-fixture-host", "--json", "--connect", endpoint],
                env={"DIMOS_DOMAIN_ID": domain},
            )
            return json.loads(output.stdout)

        eventually(lambda: self.assertTrue(describe(ROBOT_A)), 25)
        host_a, host_b = (describe(domain) for domain in (ROBOT_A, ROBOT_B))
        self.assertEqual(host_a["host_id"], host_b["host_id"], host_a)
        self.assertEqual(host_a["name"], "domain-fixture-host")
        key = f"rpc/hosts/{host_a['host_id']}/describe"
        with zenoh_session("client", endpoint) as observer:
            with observer.declare_querier("dimos/" + key) as shared:
                eventually(lambda: self.assertTrue(shared.matching_status.matching))
            with observer.declare_querier(f"dimos-domains/{ROBOT_A}/" + key) as scoped:
                self.assertFalse(scoped.matching_status.matching)


class IsolatedTests(DomainLab):
    def test_isolated_interpreter_receives_effective_cli_config(self) -> None:
        location = self.execute(
            [
                PYTHON,
                "-c",
                (
                    "from dimos.experimental.isolated_python.module import isolated_python_environment\n"
                    "from dimos.utils.data import get_project_root\n"
                    "print(isolated_python_environment(get_project_root())['UV_PROJECT_ENVIRONMENT'])"
                ),
            ]
        )
        interpreter = Path(location.stdout.strip().splitlines()[-1])
        self.execute([PYTHON, "-m", "venv", "--without-pip", str(interpreter)])
        # Give the isolated interpreter the dependencies installed by the test job.
        installed = Path(get_path("purelib"))
        site = interpreter / installed.relative_to(sys.prefix)
        site.rmdir()
        site.symlink_to(installed, target_is_directory=True)
        env = {
            "UV_OFFLINE": "1",
            "UV_NO_SYNC": "1",
            "UV_PYTHON_DOWNLOADS": "never",
            "DIMOS_DOMAIN_ID": "inherited-decoy",
            "ZENOH_CONNECT": free_endpoint(),
            "DIMOS_TRANSPORT": "lcm",
        }
        server = self.stack(
            "isolated",
            self.alpha,
            flags=[
                "--domain-id",
                ROBOT_B,
                "--zenoh-connect",
                self.endpoint,
                "--transport",
                "zenoh",
            ],
            env=env,
        )
        client_env = {"DIMOS_DOMAIN_ID": ROBOT_B}
        self.ready(server, "isolated", env=client_env)
        domain, transport, endpoint, prefix, pid = self.client("isolated", env=client_env)
        self.assertEqual((domain, transport, endpoint), (ROBOT_B, "zenoh", self.endpoint))
        self.assertEqual(Path(prefix), interpreter)
        self.assertNotEqual(int(pid), server.process.pid)


class TransportTests(DomainLab):
    def wire_domains(self) -> tuple[list[dict[str, str]], list[str]]:
        envs, addresses = [], []
        for idx in range(12):
            env = {
                "DIMOS_DOMAIN_ID": f"fixture.robot-{idx}",
                "DIMOS_TRANSPORT": "lcm",
                "PYTHONHASHSEED": "23",
            }
            address = self.client("lcm", "unused", env=env)
            other = self.client("lcm", "unused", cwd=self.beta, env=env | {"PYTHONHASHSEED": "73"})
            self.assertEqual(address, other)
            if address not in addresses:
                addresses.append(address)
                envs.append(env)
            if len(addresses) == 2:
                break
        self.assertEqual(len(addresses), 2, "all twelve domains mapped to the same address")
        return envs, addresses

    def check_delivery(
        self, envs: list[dict[str, str]], readers: list[Callable[[], list[str]]]
    ) -> None:
        tokens = [uuid4().hex, uuid4().hex]
        stops = [self.root / f"stop-{token}" for token in tokens]
        publishers = [
            self.child([PYTHON, str(HERE / "domain_client.py"), "lcm", token, str(stop)], env=env)
            for token, stop, env in zip(tokens, stops, envs, strict=True)
        ]
        seen = [set(), set()]
        try:

            def receive() -> None:
                for index, read in enumerate(readers):
                    publishers[index].check_running()
                    seen[index].update(read())
                for index, token in enumerate(tokens):
                    self.assertIn(token, seen[index])

            eventually(receive, 12)
            deadline = time.monotonic() + 0.6
            while time.monotonic() < deadline:
                receive()
                time.sleep(0.05)
            self.assertNotIn(tokens[0], seen[1])
            self.assertNotIn(tokens[1], seen[0])
        finally:
            for stop in stops:
                stop.touch()
            for publisher in publishers:
                publisher.process.wait(timeout=5)

    def test_lcm_port_buckets_deliver_to_native_subscribers(self) -> None:
        envs, urls = self.wire_domains()
        addresses = [urlparse(url) for url in urls]
        self.assertNotEqual(addresses[0].port, addresses[1].port)
        self.assertTrue(all(parse_qs(addr.query).get("ttl") == ["0"] for addr in addresses))
        readers = []
        for url in urls:
            bus = lcm.LCM(url)
            values = []
            bus.subscribe(
                ".*domain_sample.*",
                lambda channel, data, values=values: values.append(String.lcm_decode(data).data),
            )

            def read(bus: lcm.LCM = bus, values: list[str] = values) -> list[str]:
                while bus.handle_timeout(0):
                    pass
                return values

            readers.append(read)
        self.check_delivery(envs, readers)


if __name__ == "__main__":
    unittest.main(verbosity=2)
