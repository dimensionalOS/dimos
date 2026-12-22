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

from dimos.codebase_checks.sources import python_files

PATTERN = "= logging.getLogger"

# Lines that match the pattern but are legitimate uses.
WHITELIST = [
    ("dimos/utils/logging_config.py", "logger_obj = logging.getLogger(logger_name)"),
    ("dimos/utils/logging_config.py", "stdlib_logger = logging.getLogger(name)"),
    ("dimos/core/coordination/python_worker.py", "lg = logging.getLogger(name)"),
    (
        "dimos/hardware/sensors/camera/gstreamer/gstreamer_sender.py",
        'logger = logging.getLogger("gstreamer_tcp_sender")',
    ),
    ("dimos/core/test_async_module_main.py", 'target = logging.getLogger("dimos/core/module.py")'),
    (
        "dimos/agents/test_skill_result.py",
        "lg = logging.getLogger(_ANNOTATION_LOGGER)",
    ),
    (
        "dimos/visualization/rerun/websocket_server.py",
        'ws_logger = logging.getLogger("websockets.server")',
    ),
    (
        "dimos/cli/spy/conftest.py",
        "lg = logging.getLogger(_CORE_LOGGER)",
    ),
]


def _is_whitelisted(rel_path: str, line: str) -> bool:
    for allowed_path, allowed_substr in WHITELIST:
        if rel_path == allowed_path and allowed_substr in line:
            return True
    return False


def find_get_logger_usages() -> list[tuple[str, int, str]]:
    """Return a list of (rel_path, line_number, line_text) for every violation."""
    violations: list[tuple[str, int, str]] = []
    for path, name in python_files():
        # Skip this test file.
        if path.samefile(Path(__file__)):
            continue
        rel_path = name.as_posix()
        text = path.read_text(encoding="utf-8", errors="replace")
        for lineno, line in enumerate(text.splitlines(), start=1):
            if PATTERN in line and not _is_whitelisted(rel_path, line):
                violations.append((rel_path, lineno, line))
    return violations


def test_no_get_logger():
    """
    Fail if any file uses `= logging.getLogger` outside the whitelist.
    """
    violations = find_get_logger_usages()
    if violations:
        report_lines = [
            (
                f"Found {len(violations)} forbidden use(s) of `logging.getLogger`. "
                "Use `setup_logger` instead:"
            ),
            "",
            "    from dimos.utils.logging_config import setup_logger",
            "",
            "    logger = setup_logger()",
            "",
            (
                "If the usage is legitimate (e.g. standalone script, logging "
                "infrastructure, or third-party logger suppression), add it to the "
                "WHITELIST in packages/app/python/dimos/codebase_checks/test_get_logger.py."
            ),
            "",
        ]
        for path, lineno, text in violations:
            report_lines.append(f"  {path}:{lineno}: {text.strip()}")
        raise AssertionError("\n".join(report_lines))
