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

"""Standard-library entry point for a candidate. Only its pipes reach the robot host."""

from __future__ import annotations

import ast
import builtins
import ctypes
import errno
from functools import partial
import json
import math
from pathlib import Path
import resource
import sys
import traceback
from types import ModuleType, SimpleNamespace
from typing import Any, NamedTuple

# These are the only host operations the broker dispatches.
METHODS = (
    "arm.joints",
    "arm.pose",
    "arm.move_joints",
    "arm.move_pose",
    "arm.move_linear",
    "arm.home",
    "gripper.open",
    "gripper.close",
    "gripper.set",
    "gripper.range",
    "scene.objects",
    "scene.clear",
    "scene.restore",
    "observe",
    "log",
)
MAX_MESSAGE_BYTES = 64 * 1024
# Builtins that run source, look up a name given as text, or use the protocol's stdin.
REMOVED_BUILTINS = frozenset(
    "breakpoint compile delattr eval exec getattr globals input locals open setattr vars".split()
)
# Attributes without a leading "__" that lead to a frame or a code object, and so to the
# interpreter's own globals.
FRAME_ATTRIBUTES = frozenset(
    "ag_await ag_code ag_frame cr_await cr_code cr_frame cr_origin f_back f_builtins f_code "
    "f_generator f_globals f_locals gi_code gi_frame gi_yieldfrom tb_frame tb_next".split()
)


class Pose(NamedTuple):
    position: tuple[float, ...]
    orientation: tuple[float, ...]


class SceneObject(NamedTuple):
    id: str
    name: str
    position: tuple[float, ...]
    size: tuple[float, ...]


class RobotCallError(RuntimeError):
    def __init__(self, status: str, message: str) -> None:
        self.status = status
        super().__init__(message)


def _confine(seccomp_library: str = "libseccomp.so.2") -> None:
    """Restrict this single-threaded, freshly exec'd interpreter before reading user code."""
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    # Bound candidate prints to program.log. Protocol traffic uses pipes.
    resource.setrlimit(resource.RLIMIT_FSIZE, (8 << 20, 8 << 20))
    if sys.platform == "darwin":
        sandbox = ctypes.CDLL("/usr/lib/libsandbox.dylib")
        message = ctypes.c_char_p()
        if sandbox.sandbox_init(b"(version 1)(deny default)", 0, ctypes.byref(message)):
            raise RuntimeError(f"could not confine candidate: {message.value!r}")
        return
    if sys.platform != "linux":
        raise RuntimeError(f"candidate confinement is unavailable on {sys.platform}")
    resource.setrlimit(resource.RLIMIT_AS, (256 << 20, 256 << 20))
    lib = ctypes.CDLL(seccomp_library)
    lib.seccomp_init.argtypes = [ctypes.c_uint32]
    lib.seccomp_init.restype = ctypes.c_void_p
    lib.seccomp_rule_add.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint]
    lib.seccomp_syscall_resolve_name.argtypes = [ctypes.c_char_p]
    lib.seccomp_load.argtypes = [ctypes.c_void_p]
    lib.seccomp_release.argtypes = [ctypes.c_void_p]
    # libseccomp's SCMP_ACT_ERRNO and SCMP_ACT_ALLOW. Resolve syscall numbers for this ABI.
    context = lib.seccomp_init(0x00050000 | errno.EPERM)
    if not context:
        raise RuntimeError("could not create candidate syscall filter")
    try:
        for name in (
            b"read",
            b"write",
            b"close",
            b"brk",
            b"mmap",
            b"munmap",
            b"mremap",
            b"madvise",
            b"futex",
            b"clock_gettime",
            b"rt_sigreturn",
            b"exit",
            b"exit_group",
        ):
            number = lib.seccomp_syscall_resolve_name(name)
            if number < 0 or lib.seccomp_rule_add(context, 0x7FFF0000, number, 0):
                raise RuntimeError(f"could not allow candidate syscall {name!r}")
        if lib.seccomp_load(context):
            raise RuntimeError("could not install candidate syscall filter")
    finally:
        lib.seccomp_release(context)


def check_program(tree: ast.AST) -> None:
    """Raise ``ValueError`` when a program names anything that leads out of its namespace.

    Every Python function carries the globals of its module, so removing builtins is not
    enough: the names that reach them are refused before the program runs.
    """
    for node in ast.walk(tree):
        if isinstance(node, ast.MatchClass):
            # A class pattern reads attributes named by the class, not by the program text.
            raise ValueError(f"line {node.lineno}: a program may not match on a class pattern")
        if isinstance(node, ast.Name):
            names = [node.id]
        elif isinstance(node, ast.Attribute):
            names = [node.attr]
        elif isinstance(node, ast.alias):
            names = [node.name, node.asname or ""]
        else:
            continue
        for name in names:
            removed = isinstance(node, ast.Name) and name in REMOVED_BUILTINS
            if removed or name.startswith("__") or name in FRAME_ATTRIBUTES:
                raise ValueError(f"line {node.lineno}: a program may not use {name!r}")


def _import_math(name: str, *args: Any, **kwargs: Any) -> ModuleType:
    if name != "math":
        raise ImportError(f"program imports {name!r}; only math may be imported")
    return math


def _send(message: dict[str, Any]) -> None:
    print(json.dumps(message, allow_nan=False), file=sys.__stdout__, flush=True)


def _call(method: str, *args: Any, **kwargs: Any) -> Any:
    _send({"method": method, "args": args, "kwargs": kwargs})
    reply = json.loads(sys.stdin.readline())
    if "error" in reply:
        if "status" in reply:
            raise RobotCallError(reply["status"], reply["error"])
        errors = {"ValueError": ValueError, "TypeError": TypeError, "KeyError": KeyError}
        raise errors.get(reply.get("kind", ""), RuntimeError)(reply["error"])
    value = reply["result"]
    if method == "arm.pose":
        return Pose(tuple(value["position"]), tuple(value["orientation"]))
    if method == "scene.objects":
        return [
            SceneObject(obj["id"], obj["name"], tuple(obj["position"]), tuple(obj["size"]))
            for obj in value
        ]
    if method == "gripper.range":
        return tuple(value)
    if method == "observe":
        return Path(value)
    return value


def main() -> None:
    _confine(*sys.argv[1:])
    _send({"ready": True})
    request = json.loads(sys.stdin.readline())
    sys.stdout = sys.stderr
    robot = SimpleNamespace(
        arm=SimpleNamespace(), scene=SimpleNamespace(), gripper=SimpleNamespace()
    )
    for method in METHODS:
        group, _, name = method.rpartition(".")
        setattr(getattr(robot, group) if group else robot, name, partial(_call, method))
    allowed = {k: v for k, v in vars(builtins).items() if k not in REMOVED_BUILTINS}
    allowed["__import__"] = _import_math
    namespace = {
        "__name__": "candidate",
        "__file__": request["name"],
        "__builtins__": allowed,
        "RobotCallError": RobotCallError,
    }
    try:
        tree = ast.parse(request["source"], request["name"])
        check_program(tree)
        exec(compile(tree, request["name"], "exec"), namespace)
        namespace["run"](robot, SimpleNamespace(text=request["task"]))
    except BaseException:
        _send({"error": traceback.format_exc()[-MAX_MESSAGE_BYTES // 8 :]})
    else:
        _send({"done": True})


if __name__ == "__main__":
    main()
