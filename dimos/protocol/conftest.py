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

from collections.abc import Callable
import multiprocessing
from multiprocessing.synchronize import Event

import pytest

from dimos.constants import HUNG_TEST_TIMEOUT


def _run_check(ready: Event, target: Callable[..., None], args: tuple[object, ...]) -> None:
    # A spawned interpreter imports the target before entering here.
    ready.set()
    target(*args)


@pytest.fixture
def run_in_subprocess():
    """Bound deadlock checks, including cleanup that can itself block."""

    def run(target, *args):
        ctx = multiprocessing.get_context("spawn")
        ready = ctx.Event()
        process = ctx.Process(target=_run_check, args=(ready, target, args))
        try:
            process.start()
            assert ready.wait(HUNG_TEST_TIMEOUT), f"{target.__name__}: child did not start"
            process.join(timeout=10.0)
            assert process.exitcode == 0, f"{target.__name__}: exit code {process.exitcode}"
        finally:
            if process.is_alive():
                process.kill()
                process.join(timeout=2.0)
            process.close()

    return run
