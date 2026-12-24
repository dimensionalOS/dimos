# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Callable, Mapping
from datetime import datetime
import json
import logging
import logging.handlers
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import traceback
from types import TracebackType
from typing import Any

import structlog
from structlog.processors import CallsiteParameter, CallsiteParameterAdder

import dimos
from dimos.constants import DIMOS_PROJECT_ROOT, LOG_DIR

# Suppress noisy loggers
logging.getLogger("aiortc.codecs.h264").setLevel(logging.ERROR)
logging.getLogger("websockets.server").setLevel(logging.ERROR)
logging.getLogger("asyncio").setLevel(logging.ERROR)

_LOG_FILE_PATH: Path | None = None
# Only the process that selected a private startup file may move it into a run.
_STARTUP_LOG_FILE: tuple[Path, int] | None = None

_RUN_LOG_DIR: Path | None = None

_CONSOLE_OFF = False


class _ConsoleHandler(logging.StreamHandler):  # type: ignore[type-arg]
    """Prints the records of a dimOS logger."""


def turn_console_off() -> None:
    """Stop printing log records in this process, also those of loggers created later.

    Handlers of other libraries stay. Their records are not in the log file.
    """
    global _CONSOLE_OFF
    _CONSOLE_OFF = True
    for name in list(logging.Logger.manager.loggerDict):
        stdlib_logger = logging.getLogger(name)
        stdlib_logger.handlers = [
            handler
            for handler in stdlib_logger.handlers
            if not isinstance(handler, _ConsoleHandler)
        ]


def set_run_log_dir(log_dir: str | Path) -> None:
    """Set per-run log directory. Call BEFORE build(blueprint).

    Updates the global path AND migrates any existing FileHandlers on
    stdlib loggers so that logs written after this call go to the new
    directory. Records in this process's private startup file move there
    too; existing run logs are preserved. Workers inherit the env var.
    """
    global _RUN_LOG_DIR, _LOG_FILE_PATH, _STARTUP_LOG_FILE
    log_dir = Path(log_dir).resolve()
    log_dir.mkdir(parents=True, exist_ok=True)
    new_path = log_dir / "main.jsonl"
    # Viewers must be able to follow even a quiet run before its first record.
    new_path.touch(exist_ok=True)
    old_path = _LOG_FILE_PATH
    _RUN_LOG_DIR = log_dir
    _LOG_FILE_PATH = new_path
    os.environ["DIMOS_RUN_LOG_DIR"] = str(log_dir)

    # Migrate existing FileHandlers to the new path
    for logger_name in list(logging.Logger.manager.loggerDict):
        logger_obj = logging.getLogger(logger_name)
        for i, handler in enumerate(logger_obj.handlers):
            if isinstance(handler, logging.FileHandler) and handler.baseFilename != str(new_path):
                handler.close()
                new_handler = _file_handler(new_path)
                new_handler.setLevel(handler.level)
                new_handler.setFormatter(handler.formatter)
                for log_filter in handler.filters:
                    new_handler.addFilter(log_filter)
                logger_obj.handlers[i] = new_handler

    # Carry over what this process logged before the run directory existed,
    # so it does not stay behind in a per-process file.
    if (
        old_path is not None
        and _STARTUP_LOG_FILE == (old_path, os.getpid())
        and old_path.exists()
        and not old_path.samefile(new_path)
    ):
        with old_path.open("rb") as source, new_path.open("ab") as destination:
            shutil.copyfileobj(source, destination)
        old_path.unlink()
    _STARTUP_LOG_FILE = None


def _file_handler(path: Path) -> logging.handlers.RotatingFileHandler:
    # RotatingFileHandler with a size cap to prevent unbounded log growth.
    # Multiple forkserver workers may each open their own handler to the same
    # file. A concurrent rotate can lose a few lines, but that is far
    # preferable to unbounded growth causing OOM on resource-constrained
    # devices (cameras + LCM at 30 fps can write ~100 MB/min of JSON logs).
    return logging.handlers.RotatingFileHandler(
        path,
        mode="a",
        maxBytes=10 * 1024 * 1024,  # 10 MiB
        backupCount=20,
        encoding="utf-8",
        # Open the file on the first record, so a process that logs nothing
        # leaves no empty file behind.
        delay=True,
    )


def get_run_log_dir() -> Path | None:
    return _RUN_LOG_DIR


def _get_log_directory() -> Path:
    log_dir = LOG_DIR

    try:
        log_dir.mkdir(parents=True, exist_ok=True)
    except (PermissionError, OSError):
        log_dir = Path(tempfile.gettempdir()) / "dimos" / "logs"
        log_dir.mkdir(parents=True, exist_ok=True)

    return log_dir


def _get_log_file_path() -> Path:
    if _RUN_LOG_DIR is not None:
        return _RUN_LOG_DIR / "main.jsonl"
    env_log_dir = os.environ.get("DIMOS_RUN_LOG_DIR")
    if env_log_dir:
        p = Path(env_log_dir)
        p.mkdir(parents=True, exist_ok=True)
        return p / "main.jsonl"
    log_dir = _get_log_directory()
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    pid = os.getpid()
    return log_dir / f"dimos_{timestamp}_{pid}.jsonl"


def _configure_structlog() -> Path:
    global _LOG_FILE_PATH, _STARTUP_LOG_FILE

    if _LOG_FILE_PATH is not None and structlog.is_configured():
        return _LOG_FILE_PATH

    if _LOG_FILE_PATH is None:
        _LOG_FILE_PATH = _get_log_file_path()
        if _RUN_LOG_DIR is None and not os.environ.get("DIMOS_RUN_LOG_DIR"):
            _STARTUP_LOG_FILE = (_LOG_FILE_PATH, os.getpid())

    shared_processors: list[Any] = [
        structlog.stdlib.add_log_level,
        structlog.stdlib.add_logger_name,
        structlog.stdlib.PositionalArgumentsFormatter(),
        structlog.processors.TimeStamper(fmt="iso"),
        structlog.processors.StackInfoRenderer(),
        structlog.processors.UnicodeDecoder(),
        CallsiteParameterAdder(
            parameters=[
                CallsiteParameter.FUNC_NAME,
                CallsiteParameter.LINENO,
            ]
        ),
        structlog.processors.format_exc_info,  # Add this to format exception info
    ]

    structlog.configure(
        processors=[
            structlog.stdlib.filter_by_level,
            *shared_processors,
            structlog.stdlib.ProcessorFormatter.wrap_for_formatter,
        ],
        context_class=dict,
        logger_factory=structlog.stdlib.LoggerFactory(),
        cache_logger_on_first_use=True,
    )

    return _LOG_FILE_PATH


_CONSOLE_PATH_WIDTH = 30
_CONSOLE_USE_COLORS = hasattr(sys.stdout, "isatty") and sys.stdout.isatty()

_CONSOLE_LEVEL_COLORS = {
    "dbg": "\033[1;36m",  # bold cyan
    "inf": "\033[1;32m",  # bold green
    "war": "\033[1;33m",  # bold yellow
    "err": "\033[1;31m",  # bold red
    "cri": "\033[1;31m",  # bold red
}
_CONSOLE_RESET = "\033[0m"
_CONSOLE_FIXED = "\033[2m"  # dim
_CONSOLE_TEXT = "\033[0;34m"  # blue
_CONSOLE_KEY = "\033[0;36m"  # cyan
_CONSOLE_VAL = "\033[0;35m"  # magenta
_CONSOLE_EQ = "\033[0;37m"  # white
_ANSI_ESCAPE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def _strip_ansi(value: Any, memo: dict[int, Any] | None = None) -> Any:
    """Remove embedded terminal formatting without mutating structured log values."""
    if isinstance(value, str):
        return _ANSI_ESCAPE.sub("", value)
    if not isinstance(value, (Mapping, list, tuple)):
        return value
    if memo is None:
        memo = {}
    if id(value) in memo:
        return memo[id(value)]
    if isinstance(value, Mapping):
        mapping: dict[Any, Any] = {}
        memo[id(value)] = mapping
        mapping.update(
            (_strip_ansi(key, memo), _strip_ansi(item, memo)) for key, item in value.items()
        )
        return mapping
    if isinstance(value, list):
        sequence: list[Any] = []
        memo[id(value)] = sequence
        sequence.extend(_strip_ansi(item, memo) for item in value)
        return sequence
    items = tuple(_strip_ansi(item, memo) for item in value)
    # A tuple can recur through a list or dict, which may already have copied it.
    return memo.setdefault(id(value), items)


def _strip_ansi_processor(
    logger: Any, method_name: str, event_dict: Mapping[str, Any]
) -> dict[str, Any]:
    return {_strip_ansi(key): _strip_ansi(value) for key, value in event_dict.items()}


def _json_dumps(event_dict: Mapping[str, Any], *, default: Callable[[Any], Any]) -> str:
    # JSONRenderer supplies its fallback for __structlog__ and repr. Clean its
    # output too: these objects have not been converted to strings yet.
    def plain_default(value: Any) -> Any:
        return _strip_ansi(default(value))

    return json.dumps(_strip_ansi(event_dict), default=plain_default)


def _module_first(kv: tuple[str, Any]) -> tuple[bool, str]:
    """Sort key pinning module first: interleaved lines are scanned by process."""
    return (kv[0] != "module", kv[0])


def _compact_console_processor(logger: Any, method_name: str, event_dict: Mapping[str, Any]) -> str:
    """Format log lines as: HH:MM:SS.mmm [lvl][file.py              ] Event key=value ..."""
    # Objects such as transports embed colors in their string representations.
    # Only the console renderer should add colors, after this cleanup.
    event_dict = _strip_ansi_processor(logger, method_name, event_dict)

    # Time — HH:MM:SS.mmm
    timestamp = event_dict.pop("timestamp", "")
    if timestamp:
        try:
            # The record stamp is UTC. Print local time, like run ids and the agent output.
            dt = datetime.fromisoformat(timestamp.replace("Z", "+00:00")).astimezone()
            time_str = dt.strftime("%H:%M:%S") + f".{dt.microsecond // 1000:03d}"
        except (ValueError, AttributeError):
            time_str = str(timestamp)[:12]
    else:
        now = datetime.now()
        time_str = now.strftime("%H:%M:%S") + f".{now.microsecond // 1000:03d}"

    # Level — 3-letter lowercase abbreviation
    level = event_dict.pop("level", "???")
    level_short = level[:3].lower()

    # File path — fixed width, truncated from the left, padded on the right
    file_path = event_dict.pop("logger", "")
    if len(file_path) > _CONSOLE_PATH_WIDTH:
        file_path = file_path[-_CONSOLE_PATH_WIDTH:]
    file_path = f"{file_path:<{_CONSOLE_PATH_WIDTH}s}"

    # Event message
    event = event_dict.pop("event", "")
    event = _strip_ansi(f"{event}")

    # Traceback rendered by format_exc_info, printed under the line
    exception = event_dict.pop("exception", "")

    # Remove internal / callsite / exception fields
    for key in (
        "func_name",
        "lineno",
        "exc_info",
        "exception_type",
        "exception_message",
        "traceback_lines",
        "_record",
        "_from_structlog",
    ):
        event_dict.pop(key, None)

    # Converting custom objects to text can introduce additional colors.
    event_dict = {key: _strip_ansi(f"{value}") for key, value in event_dict.items()}

    # Assemble the line
    if _CONSOLE_USE_COLORS:
        R = _CONSOLE_RESET
        color = _CONSOLE_LEVEL_COLORS.get(level_short, "")
        line = (
            f"{_CONSOLE_FIXED}{time_str}{R} "
            f"{color}[{level_short}]{R}"
            f"{_CONSOLE_FIXED}[{file_path}]{R} "
            f"{_CONSOLE_TEXT}{event}{R}"
        )
        if event_dict:
            kv_parts = " ".join(
                f"{_CONSOLE_KEY}{k}{_CONSOLE_EQ}={_CONSOLE_VAL}{v}{R}"
                for k, v in sorted(event_dict.items(), key=_module_first)
            )
            line += " " + kv_parts
    else:
        kv_str = " ".join(f"{k}={v}" for k, v in sorted(event_dict.items(), key=_module_first))
        line = f"{time_str} [{level_short}][{file_path}] {event}"
        if kv_str:
            line += " " + kv_str

    if exception:
        line += f"\n{_strip_ansi(f'{exception}')}"

    return line


def _logger_name(filename: str) -> str:
    """Name a logger by its file. A dimos file has the same name in a checkout and in a wheel."""
    path = Path(filename)
    for folder in dimos.__path__:
        if path.is_relative_to(folder):
            return str("dimos" / path.relative_to(folder))
    if path.is_relative_to(DIMOS_PROJECT_ROOT):
        parts = path.relative_to(DIMOS_PROJECT_ROOT).parts
        # What a package holds next to dimos/, such as the gateway, is installed without the
        # folder of the package.
        if parts[0] == "packages" and parts[2:3] == ("python",):
            parts = parts[3:]
        return str(Path(*parts))
    return filename


def setup_logger(*, level: int | None = None) -> Any:
    """Set up a structured logger using structlog.

    Args:
        level: The logging level.

    Returns:
        A configured structlog logger instance.
    """

    name = _logger_name(sys._getframe(1).f_code.co_filename)

    log_file_path = _configure_structlog()

    if level is None:
        level_name = os.getenv("DIMOS_LOG_LEVEL", "INFO")
        level = getattr(logging, level_name)

    stdlib_logger = logging.getLogger(name)

    # Remove any existing handlers.
    if stdlib_logger.hasHandlers():
        stdlib_logger.handlers.clear()

    stdlib_logger.setLevel(level)
    stdlib_logger.propagate = False

    if not _CONSOLE_OFF:
        console_handler = _ConsoleHandler(sys.stdout)
        console_handler.setLevel(level)
        console_formatter = structlog.stdlib.ProcessorFormatter(
            processor=_compact_console_processor,
        )

        console_handler.setFormatter(console_formatter)
        stdlib_logger.addHandler(console_handler)

    file_handler = _file_handler(log_file_path)
    file_handler.setLevel(level)
    file_formatter = structlog.stdlib.ProcessorFormatter(
        processors=[
            structlog.stdlib.ProcessorFormatter.remove_processors_meta,
            structlog.processors.JSONRenderer(serializer=_json_dumps),
        ],
    )

    file_handler.setFormatter(file_formatter)
    stdlib_logger.addHandler(file_handler)

    return structlog.wrap_logger(stdlib_logger, wrapper_class=structlog.stdlib.BoundLogger)


def setup_exception_handler() -> None:
    def handle_exception(
        exc_type: type[BaseException],
        exc_value: BaseException,
        exc_traceback: TracebackType | None,
    ) -> None:
        # Don't log KeyboardInterrupt
        if issubclass(exc_type, KeyboardInterrupt):
            sys.__excepthook__(exc_type, exc_value, exc_traceback)
            return

        # Get a logger for uncaught exceptions
        logger = setup_logger()

        # Uncaught exceptions must remain visible even when error logging is disabled.
        if not logger.isEnabledFor(logging.ERROR):
            sys.__excepthook__(exc_type, exc_value, exc_traceback)
            return

        # The console handler prints the traceback under the line
        logger.error(
            "Uncaught exception occurred",
            exc_info=(exc_type, exc_value, exc_traceback),
            exception_type=exc_type.__name__,
            exception_message=str(exc_value),
            traceback_lines=traceback.format_exception(exc_type, exc_value, exc_traceback),
        )

    # Set our custom exception handler
    sys.excepthook = handle_exception
