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


from pathlib import Path

from dimos.core.testing import run_daemon_over_zenoh


def test_daemon_reports_its_mcp_endpoint(tmp_path: Path, unused_tcp_port: int) -> None:
    run_log, status = run_daemon_over_zenoh(
        tmp_path, "demo-mcp-stress-test", "--mcpserver.port", str(unused_tcp_port), dotenv=True
    )

    endpoint = f"http://127.0.0.1:{unused_tcp_port}/mcp"
    assert endpoint in run_log
    assert endpoint in status
