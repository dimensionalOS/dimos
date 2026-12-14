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

"""The robot-use agent's ``robot``: RobotUseModule over RPC, with the camera geometry local.

:func:`cell_setup` is the cells sandbox setup for robot-use conversations
(``CellsModule`` with ``setup="dimos.agents.robot_use.client:cell_setup"``). It defines
``robot``, ``np``, ``math``, ``cv2`` and the robot API's exceptions; after each cell it shows the
pictures the robot took and adds the step counts to the reply's ``status``.

``robot.<method>(...)`` is ``RobotUseModule.<method>`` over RPC; ``to_pixel`` and ``to_world``
run in the cell on camera models fetched once (each camera's ``CameraInfo`` and its tf pose, as
``CameraView``s), until the next robot call (which may move the robot or pin a new picture).
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
import math
from typing import Any, Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.agents.cells.sandbox import Picture, Session, encode_picture
from dimos.agents.robot_use import geometry, types as api
from dimos.core.rpc_client import with_rpc_timeout
from dimos.msgs.agent_msgs.RobotTask import RobotTask
from dimos.perception.camera_view import CameraView
from dimos.porcelain.module_handle import ModuleHandle
from dimos.protocol.rpc.rpc_utils import RemoteError
from dimos.spec.utils import Spec


class RobotUseSpec(Spec, Protocol):
    """The robot-use module (``RobotUseModule``, or a robot's subclass of it), as its
    RPCs show it."""

    def description(self) -> str: ...

    def pictures(self) -> list[tuple[str, Any]]: ...

    def status(self) -> dict[str, Any]: ...


def find_robot_use(app: Any) -> ModuleHandle:
    """The deployed robot-use module, whichever robot's subclass it is."""
    return app.find_module_by_spec(RobotUseSpec)  # type: ignore[no-any-return]


#: RobotUseModule's robot API RPCs: the public methods and the camera models.
ROBOT_METHODS = (*api.PUBLIC_METHODS, *api.INTERNAL_METHODS)

#: Robot methods the cell computes itself from camera models (see ``RobotUseModule.camera_models``).
LOCAL_METHODS = ("to_pixel", "to_world")


class RobotUseClient:
    """RobotUseModule's robot API, ``pictures`` and ``status`` RPCs, through its module proxy.

    Args:
        module: Returns the module's handle, e.g. ``lambda: find_robot_use(app)``;
            called on first use and again after a failed call.
        call_timeout_s: Longest one robot call may take (a long move or wait).
    """

    def __init__(
        self, module: Callable[[], ModuleHandle], *, call_timeout_s: float = 900.0
    ) -> None:
        self._resolve = module
        self._module: Any = None
        self.call_timeout_s = call_timeout_s

    def _handle(self) -> Any:
        if self._module is None:
            self._module = self._resolve()
        return self._module

    def _rpc(self, method: str, *args: Any, **kwargs: Any) -> Any:
        try:
            call = getattr(self._handle(), method)
            if method in ROBOT_METHODS:  # as long as a move or a wait runs
                call = with_rpc_timeout(call, self.call_timeout_s)
            return call(*args, **kwargs)
        except Exception:
            self._module = None
            raise

    def call(self, name: str, *args: Any, **kwargs: Any) -> Any:
        """Runs ``robot.<name>(*args, **kwargs)``; a failure raises the robot API's exception."""
        try:
            return self._rpc(name, *args, **kwargs)
        except Exception as error:
            raise robot_error(name, error) from None

    def pictures(self) -> list[tuple[str, NDArray[np.uint8]]]:
        """The pictures robot calls took since the last ask, as (label, RGB array)."""
        return [(str(label), np.asarray(image)) for label, image in self._rpc("pictures")]

    def description(self) -> str:
        """The robot as the agent needs to know it."""
        return str(self._rpc("description"))

    def status(self) -> dict[str, Any]:
        """``{"step", "steps_left", "over"}``."""
        status: dict[str, Any] = self._rpc("status")
        return status


def robot_error(name: str, error: Exception) -> api.RobotError:
    """The robot API exception a failed RPC to ``RobotUseModule.<name>`` stands for.

    RPC rebuilds only builtin exceptions; the robot API's own arrive as ``RemoteError`` with
    their type's name and args (message, details), and are rebuilt here.
    """
    if isinstance(error, api.RobotError):
        return error
    if isinstance(error, RemoteError):
        module, _, type_name = error.remote_type.rpartition(".")
        cls = api.ERRORS.get(type_name) if module == api.__name__ else None
        if cls is not None:
            return cls(*error.args)
        message = error.args[0] if error.args else error.remote_type
        return api.RobotError(f"robot.{name} failed: {message}")
    if isinstance(error, (TypeError, ValueError)):
        return api.RobotError(f"robot.{name}: {error}")
    return api.RobotError(f"robot.{name} failed: {type(error).__name__}: {error}")


class RobotProxy:
    """The cell's ``robot``: each public method is a :meth:`RobotUseClient.call`."""

    def __init__(self, client: RobotUseClient, methods: Sequence[str] = api.PUBLIC_METHODS) -> None:
        self._client = client
        self._methods = tuple(methods)
        # Camera models by the snapshot asked for; any other robot call may move the robot
        # or pin a new picture, so it empties this.
        self._models: dict[int | None, dict[str, Any]] = {}

    def _camera(
        self, cam: str | None, snapshot: int | None, which: str
    ) -> tuple[CameraView, float]:
        models = self._models.get(snapshot)
        if models is None:
            models = self._client.call("camera_models", snapshot)
            self._models[snapshot] = models
        aliases = models["aliases"]
        name = (
            models["overview"]
            if cam is None
            else aliases.get(cam)
            if isinstance(cam, str)
            else None
        )
        if name is None:
            raise api.RobotError(f"unknown camera {cam!r}; use one of {', '.join(sorted(aliases))}")
        return geometry.camera_from_data(models[which][name]), float(models["table_z"])

    def _to_world(
        self, cam: str, uv: Any, *, z: float | None = None, snapshot: int | None = None
    ) -> Any:
        camera, table_z = self._camera(cam, snapshot, "snapshot")
        return geometry.to_world(camera, uv, table_z if z is None else float(z))

    def _to_pixel(self, xyz: Any, cam: str | None = None) -> Any:
        camera, _ = self._camera(cam, None, "latest")
        return geometry.to_pixel(camera, xyz)

    def __getattr__(self, name: str) -> Callable[..., Any]:
        if name.startswith("_") or name not in self._methods:
            raise AttributeError(f"robot has no {name!r}; methods: {', '.join(self._methods)}")

        def call(*args: Any, **kwargs: Any) -> Any:
            try:
                if name == "to_world":
                    return self._to_world(*args, **kwargs)
                if name == "to_pixel":
                    return self._to_pixel(*args, **kwargs)
            except (TypeError, ValueError) as error:
                raise api.RobotError(f"robot.{name}: {error}") from None
            self._models.clear()
            return self._client.call(name, *args, **kwargs)

        call.__name__ = name
        return call

    def __dir__(self) -> list[str]:
        return list(self._methods)

    def __repr__(self) -> str:
        return f"<robot: {', '.join(self._methods)}>"


def cell_setup(session: Session) -> None:
    """The sandbox setup for robot-use conversations."""
    import cv2  # heavy native extension: imported where it is used

    client = RobotUseClient(lambda: find_robot_use(session.app))
    session.namespace.update(
        robot=RobotProxy(client), np=np, math=math, cv2=cv2, **dict(api.ERRORS)
    )

    def after_cell() -> dict[str, Any]:
        try:
            for label, image in client.pictures():
                session.show(image, label)
            numbers = client.status()
        except Exception as error:
            return {"robot": f"{type(error).__name__}: {error}"}
        return {"step": numbers["step"], "steps_left": numbers["steps_left"]}

    session.after_cell(after_cell)


def task_card(task: RobotTask, step: int) -> str:
    """The opening message's text: the task, its step limit and the steps used so far."""
    lines = [
        "# Task",
        task.instruction.strip(),
        "",
        task.detailed_instruction.strip(),
        "",
        f"Step limit: {task.step_limit} steps; used so far: {step}.",
        "The pictures below were taken just now from every camera.",
    ]
    return "\n".join(lines)


def opening(
    client: RobotUseClient, task: RobotTask, quality: int = 90
) -> tuple[str, list[Picture]]:
    """The conversation's first message: the robot's description, the task card and the
    pictures all cameras take now."""
    client.call("look", "all")
    card = task_card(task, int(client.status()["step"]))
    description = client.description().strip()
    if description:
        card = f"# This robot\n{description}\n\n{card}"
    return card, [(label, encode_picture(image, quality)) for label, image in client.pictures()]
