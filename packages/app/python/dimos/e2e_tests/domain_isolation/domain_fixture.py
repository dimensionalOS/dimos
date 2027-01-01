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

import os
import sys
from typing import Any

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.experimental.isolated_python.module import IsolatedPythonModule
from dimos.msgs.std_msgs.String import String


class DomainProbe(Module):
    samples: Out[String]

    @rpc
    def identify(self) -> str:
        return os.environ["DOMAIN_E2E_ROBOT"]

    @rpc
    def emit(self, token: str) -> str:
        value = f"{self.identify()}:{token}"
        self.samples.publish(String(value))
        return value


class SampleReceiver(Module):
    samples: In[String]

    @rpc
    def start(self) -> None:
        super().start()
        self._received: list[str] = []
        self.samples.subscribe(lambda sample: self._received.append(sample.data))

    @rpc
    def received(self) -> list[str]:
        return self._received.copy()


class AlphaOnly(SampleReceiver):
    alpha_only: Out[String]


class BetaOnly(SampleReceiver):
    beta_only: Out[String]


class ControlCoordinator(Module):
    @rpc
    def get_active_tasks(self) -> list[str]:
        return [os.environ["DOMAIN_E2E_ROBOT"] + "-task"]

    @rpc
    def task_invoke(self, task_name: str, method: str, kwargs: dict[str, Any]) -> Any:
        return {"fixture": os.environ["DOMAIN_E2E_ROBOT"] + "-status"}

    @rpc
    def set_activated(self, activated: bool) -> None:
        raise AssertionError("unexpected activation request")

    @rpc
    def set_dry_run(self, dry_run: bool) -> None:
        raise AssertionError("unexpected dry-run request")

    @rpc
    def cancel_trajectory(self) -> None:
        raise AssertionError("unexpected trajectory request")


class IsolatedProbe(IsolatedPythonModule):
    project_dir = "."
    implementation = "domain_fixture:IsolatedImplementation"

    def _run_command(self, *command: str) -> list[str]:
        # The test provisions this venv with the job's packages. An editable
        # overlay would try to rebuild core offline when generated messages change.
        return ["uv", "run", "--no-sync", *command]

    @rpc
    def settings(self) -> list[str]:
        raise NotImplementedError


class IsolatedImplementation(IsolatedProbe):
    @rpc
    def settings(self) -> list[str]:
        return [
            global_config.domain_id,
            global_config.transport,
            global_config.zenoh_connect,
            sys.prefix,
            str(os.getpid()),
        ]


alpha = autoconnect(DomainProbe.blueprint(), AlphaOnly.blueprint(), ControlCoordinator.blueprint())
beta = autoconnect(DomainProbe.blueprint(), BetaOnly.blueprint(), ControlCoordinator.blueprint())
isolated = autoconnect(IsolatedProbe.blueprint())
