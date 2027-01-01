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

"""Check that each injected routing fault trips its original acceptance assertion."""

import sys
import unittest

import zenoh

from dimos.e2e_tests.domain_isolation.test_domain_isolation import ROBOT_A, ROBOT_B, ExplicitPair


class MisroutedFabric(ExplicitPair):
    shell_domains = ((ROBOT_A, "alpha"), (ROBOT_A, "beta"))

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        source = f"dimos-domains/{ROBOT_A}/"
        target = f"dimos-domains/{ROBOT_B}/"

        def forward(sample: zenoh.Sample) -> None:
            cls.router.put(target + str(sample.key_expr).removeprefix(source), sample.payload)

        relay = cls.router.declare_subscriber(source + "**/samples/**", forward)
        cls.addClassCleanup(relay.undeclare)


def main() -> int:
    shell = "test_shell_flag"
    stream = "test_discovered_stream_delivers_only_its_own_domain"
    result = unittest.TestResult()
    unittest.TestSuite(MisroutedFabric(name) for name in (shell, stream)).run(result)
    failures = {
        case.id().rsplit(".", 1)[-1]: next(
            (line for line in trace.splitlines() if line.startswith("AssertionError:")), trace
        )
        for case, trace in result.failures
    }
    for name, failure in failures.items():
        print(name, failure)
    for _, error in result.errors:
        print(error, file=sys.stderr)
    return int(
        not (
            result.testsRun == 2
            and not result.errors
            and "'alpha' != 'beta'" in failures.get(shell, "")
            and "unexpectedly found" in failures.get(stream, "")
        )
    )


if __name__ == "__main__":
    sys.exit(main())
