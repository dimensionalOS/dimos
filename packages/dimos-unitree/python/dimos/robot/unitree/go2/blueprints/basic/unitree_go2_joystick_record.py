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

"""Drive-and-record blueprint for the Go2: the operator's input next to what the dog gets.

Raw inputs only: the pygame KeyboardTeleop drives ``cmd_vel`` straight into the Go2, which
streams lidar, odom, tf and the camera. Rerun is display only. Run it with ``--record`` to
store all of them. No mapper or navigation, so nothing grows with the distance covered, and
the viewer holds a fixed memory limit. Rebuild the map from the recording with
``dimos map global <memory.db> --carve --pgo-tol 0``.

Usage:
    dimos --record run unitree-go2-joystick-record --robot-ip <ip>
    dimos --replay-db recordings/<run-id>/memory.db run replay
"""

from dataclasses import dataclass, field
from functools import partial
from typing import Any

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.robot.unitree.go2.blueprints.basic.unitree_go2_basic import rerun_config
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.robot.unitree.keyboard_teleop import JOY_BUTTONS, KeyboardTeleop
from dimos.visualization.vis_module import vis_module

_VELOCITY_AXES = ("linear_x", "linear_y", "angular_z")
_VELOCITY_COLORS = [(80, 200, 120), (240, 170, 60), (90, 160, 255)]
_VIEWER_MEMORY_LIMIT = "2GB"


def _plot_twist(name: str, twist: Any) -> Any:
    import rerun as rr

    return [(f"plots/{name}", rr.Scalars([twist.linear.x, twist.linear.y, twist.angular.z]))]


@dataclass
class _KeysText:
    """Joystick -> one text line per key change, e.g. ``W + SHIFT``."""

    _last: list[int] | None = field(default=None, init=False)

    def __call__(self, joy: Any) -> Any:
        import rerun as rr

        buttons = list(joy.buttons)
        if buttons == self._last:
            return []
        self._last = buttons
        held = [name.upper() for name, on in zip(JOY_BUTTONS, buttons, strict=False) if on]
        return [("logs/keys", rr.TextLog(" + ".join(held) or "(released)"))]


def _velocity_series(rr: Any) -> Any:
    return rr.SeriesLines(
        names=list(_VELOCITY_AXES),
        colors=_VELOCITY_COLORS,
        interpolation_mode=rr.components.InterpolationMode.StepAfter,
    )


def _record_rerun_blueprint() -> Any:
    """Camera and the operator plots on the left, the live lidar scan around the dog on the right."""
    import rerun as rr
    import rerun.blueprint as rrb

    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(origin="world/color_image", name="Camera"),
                rrb.TimeSeriesView(origin="plots/odom", name="odom"),
                rrb.TimeSeriesView(origin="plots/cmd_vel", name="cmd_vel"),
                rrb.TextLogView(origin="logs/keys", name="keys"),
                row_shares=[3, 1, 1, 1],
            ),
            rrb.Spatial3DView(
                origin="world",
                name="3D",
                background=rrb.Background(kind="SolidColor", color=[0, 0, 0]),
                line_grid=rrb.LineGrid3D(
                    plane=rr.components.Plane3D.XY.with_distance(0.5),
                ),
            ),
            column_shares=[1, 2],
        ),
        rrb.TimePanel(state="hidden"),
        rrb.SelectionPanel(state="hidden"),
    )


record_rerun_config: dict[str, Any] = {
    **rerun_config,
    "blueprint": _record_rerun_blueprint,
    "visual_override": {
        **rerun_config["visual_override"],
        "world/cmd_vel": partial(_plot_twist, "cmd_vel"),
        "world/joystick": _KeysText(),
    },
    "static": {
        **rerun_config["static"],
        "plots/cmd_vel": _velocity_series,
    },
    "memory_limit": _VIEWER_MEMORY_LIMIT,
}

_viewer = vis_module(viewer_backend=global_config.viewer, rerun_config=record_rerun_config)
if global_config.viewer == "rerun":
    # Only the viewer, an optional package, has it. Here the keyboard drives.
    from dimos.visualization.rerun.websocket_server import RerunWebSocketServer

    _viewer = _viewer.disabled_modules(RerunWebSocketServer)

unitree_go2_joystick_record = autoconnect(
    GO2Connection.blueprint(), KeyboardTeleop.blueprint(), _viewer
).global_config(n_workers=4, robot_model="unitree_go2")
