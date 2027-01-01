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

"""The plan-body overlay."""

from dataclasses import replace
import math

import numpy as np
from numpy.typing import NDArray
import pytest

pytest.importorskip("dimos.registry.visualization", reason="dimos-visualization is not installed")

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Path import Path
from dimos.navigation.embodiment.go2 import GO2
from dimos.navigation.local_planner.viz import (
    motion_visual_override,
    plan_clearance,
    render_body,
    render_plan,
)
from dimos.navigation.spec import NO_HEADING


def _pose(x: float, y: float, yaw: float = 0.0) -> PoseStamped:
    return PoseStamped(
        frame_id="odom",
        position=Vector3(x, y, 0.0),
        orientation=Quaternion.from_euler(Vector3(0, 0, yaw)),
    )


def _plan(n: int = 40, yaw: float = 0.0) -> Path:
    return Path(frame_id="odom", poses=[_pose(k * 0.1, 0.0, yaw) for k in range(n)])


def _stamp(plan: Path, speeds: NDArray[np.float64]) -> Path:
    """Per-segment speeds as stamp deltas over the 0.1 m spacing, the planner's dialect."""
    ts = np.concatenate([[0.0], np.cumsum(0.1 / speeds)])
    for pose, t in zip(plan.poses, ts, strict=True):
        pose.ts = float(t)
    return plan


def _rgba(boxes) -> NDArray[np.float64]:
    """rerun packs colors as u32 0xRRGGBBAA, not as rows."""
    packed = np.asarray(boxes.colors.pa_array.to_pylist(), dtype=np.uint32)
    return np.column_stack(
        [(packed >> 24) & 0xFF, (packed >> 16) & 0xFF, (packed >> 8) & 0xFF, packed & 0xFF]
    )


def test_boxes_are_subsampled_by_arc_not_by_index() -> None:
    """Every waypoint would be an opaque wall hiding the geometry it shows."""
    plan = _plan()  # 3.9 m of plan discretised at 0.1 m
    boxes = render_body(plan, GO2, stride_m=0.35)
    n = len(boxes.centers.pa_array)
    assert 8 <= n <= 14, f"{n} boxes for 3.9 m at 0.35 m stride"
    # ...and the stride is what sets it, not the waypoint count
    assert len(render_body(plan, GO2, stride_m=1.0).centers.pa_array) < n


def test_a_plan_end_without_a_heading_is_drawn_facing_the_heading_before_it() -> None:
    plan = _plan(yaw=0.7)
    plan.poses[-1].orientation = Quaternion(*NO_HEADING)
    angles = render_body(plan, GO2).rotation_axis_angles.pa_array.to_pylist()
    assert angles[-1]["angle"] == pytest.approx(0.7, abs=1e-6)


def test_colour_tracks_the_precision_the_planner_stamped() -> None:
    """The colour channel is decoded from the path, not passed alongside it."""
    fast, slow = GO2.max_speed, GO2.min_speed
    plan = _stamp(
        _plan(), np.concatenate([np.full(14, fast), np.full(11, slow), np.full(14, fast)])
    )

    room = plan_clearance(plan, GO2)
    assert room is not None
    assert room.min() <= 0.05 and room.max() >= 0.34

    colors = _rgba(render_body(plan, GO2))
    reds = [c for c in colors if c[0] > 200 and c[1] < 100]
    greens = [c for c in colors if c[1] > 200 and c[0] < 100]
    assert len(reds), "the pinched middle drew no at-floor box"
    assert len(greens), "the open ends drew no roomy box"


def test_an_unstamped_plan_draws_one_flat_colour() -> None:
    """No pinch is claimed where no precision was stamped.

    Freshly built poses carry wall-clock stamps microseconds apart, so the
    decoder clips the absurd speed to cruise rather than returning None. It
    must not manufacture a varying profile out of noise: every box comes out
    the same colour.
    """
    plan = _plan()  # never stamped
    room = plan_clearance(plan, GO2)
    assert room is not None and len(np.unique(np.round(room, 6))) == 1
    colors = _rgba(render_body(plan, GO2))
    assert len({tuple(c[:3]) for c in colors}) == 1


def test_the_veto_stub_is_drawn_rather_than_blanked() -> None:
    """An empty viewport reads as a dead module; a refusal must look refused."""
    veto = render_body(Path(frame_id="odom", poses=[_pose(1.0, 2.0, 0.5)]), GO2)
    assert veto is not None
    assert len(veto.centers.pa_array) == 1
    # an EMPTY path is different: hold the last good picture
    assert render_body(Path(frame_id="odom", poses=[]), GO2) is None


def test_the_box_sits_on_the_body_not_on_the_pose_point() -> None:
    """center_off is along the pose's own heading, so yaw has to rotate it."""
    facing_y = render_body(_plan(yaw=math.pi / 2), replace(GO2, center_off=-0.10, envelope=()))
    cx, cy, _ = facing_y.centers.pa_array.to_pylist()[0]
    # the yaw round-trips through a float32 quaternion, so this is not exact
    assert abs(cx - 0.0) < 1e-6, "offset leaked into x while facing +y"
    assert abs(cy - (-0.10)) < 1e-6


def test_the_plan_pins_its_frame_and_draws_its_body_off_the_one_path_topic() -> None:
    import rerun as rr

    drawn = render_plan(_plan(), GO2)
    assert drawn is not None
    by_entity = {e: type(a) for e, a in drawn}
    assert by_entity == {"world/path": rr.Transform3D, "world/path/body": rr.Boxes3D}
    assert drawn[0] == ("world/path", rr.Transform3D(parent_frame="tf#/odom"))
    # a refusal stub is drawn too, so it is not mistaken for a dead module
    veto = render_plan(Path(frame_id="odom", poses=[_pose(1.0, 2.0)]), GO2)
    assert veto is not None and veto[-1][0] == "world/path/body"
    # an empty path is "no route": hold the last picture rather than blank it
    assert render_plan(Path(frame_id="odom", poses=[]), GO2) is None
    assert set(motion_visual_override(GO2, body_dilate_m=-0.03)) == {
        "world/path",
        "world/ground_support",
    }
