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
import math

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CAP_MOVEMENT
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.raw.vision_msgs.Detection3D import Detection3D
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.navigation.base import NavigationState
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec

MAX_LISTED = 5
STOP_SHORT = 0.8  # meters


class ObjectFinder(Module):
    """Finds objects on the map and walks to them."""

    placed_objects: In[Detection3DArray]
    odom: In[PoseStamped]
    goal_reached: In[Bool]
    clicked_point: In[PointStamped]
    goal_request: In[PoseStamped]
    stop_movement: In[Bool]

    _navigation: NavigationInterfaceSpec
    _objects: list[Detection3D] = []
    _robot: PoseStamped | None = None
    _going_to: Detection3D | None = None
    _turning: bool = False
    _tried_closer_side: bool = False

    async def handle_placed_objects(self, objects: Detection3DArray) -> None:
        self._objects = objects.detections
        # The object can move during the walk.
        for found in self._objects:
            if self._going_to is not None and found.id == self._going_to.id:
                self._going_to = found

    async def handle_odom(self, odom: PoseStamped) -> None:
        self._robot = odom

    async def handle_goal_reached(self, reached: Bool) -> None:
        target, robot = self._going_to, self._robot
        if target is None or robot is None:
            return
        try:
            state = self._navigation.get_state()
        except Exception:
            self._give_up()
            raise
        # Still busy means an older goal ended.
        if state != NavigationState.IDLE:
            return
        if reached.data and not self._turning:
            # It may have arrived from another side.
            self._turning = True
            self._set_goal(_facing(target, robot, robot.position))
            return
        if not self._turning and not self._tried_closer_side:
            # The object's middle can be unreachable.
            self._tried_closer_side = True
            self._set_goal(_facing(target, robot, _in_front(target, robot)))
            return
        if self._turning:
            outcome = f"Stopped {_distance(target, robot):.1f} m from {_name(target)}."
            if not reached.data:
                outcome += " Could not turn to face it."
        else:
            outcome = f"Could not reach {_name(target)}."
        if all(found.id != target.id for found in self._objects):
            outcome += " It is no longer on the map, so look for it again."
        self._finish(outcome)

    async def handle_clicked_point(self, clicked: PointStamped) -> None:
        self._sent_away()

    async def handle_goal_request(self, goal: PoseStamped) -> None:
        self._sent_away()

    def _sent_away(self) -> None:
        # The planner already follows the other goal.
        if self._going_to is not None:
            self._finish(f"Someone sent the robot away from {_name(self._going_to)}.")

    async def handle_stop_movement(self, stop: Bool) -> None:
        if stop.data and self._going_to is not None:
            # Another goal may have just been sent.
            self._finish(f"Someone stopped the walk to {_name(self._going_to)}.")
            self._navigation.cancel_goal(reason="ObjectFinder: someone took over")

    @skill
    async def find_object(self, name: str) -> str:
        """List the closest objects with this name.

        Args:
            name: a kind of object, such as chair, or one object, such as chair 12
        """
        matches = self._closest_first(name)
        if not matches or self._robot is None:
            return self._not_found(name)
        lines = [f"Found {len(matches)}, closest first:"]
        for found in matches[:MAX_LISTED]:
            place = found.bbox.center.position
            distance = _distance(found, self._robot)
            lines.append(f"{_name(found)}: {distance:.1f} m away, x={place.x:.1f}, y={place.y:.1f}")
        return "\n".join(lines)

    @skill(uses=[CAP_MOVEMENT], lifecycle="background")
    async def go_to_object(self, name: str) -> str:
        """Walk to the closest object with this name.

        Returns right away. An update follows when the robot stops.

        Args:
            name: a kind of object, such as chair, or one object, such as chair 12
        """
        self.start_tool("go_to_object")
        matches = self._closest_first(name)
        if not matches or self._robot is None:
            if self._going_to is None:
                self._finish()
                return self._not_found(name)
            return f"{self._not_found(name)} Still walking to {_name(self._going_to)}."
        self._going_to = matches[0]
        self._turning = False
        self._tried_closer_side = False
        # The planner picks a free spot nearby.
        self._set_goal(_facing(matches[0], self._robot, matches[0].bbox.center.position))
        return f"Walking to {_name(matches[0])}. Call stop_going to cancel."

    @skill
    async def stop_going(self) -> str:
        """Stop walking to an object."""
        if self._going_to is None:
            return "Not walking to an object."
        # Send no more goals, even if this fails.
        self._turning = True
        self._navigation.cancel_goal(reason="ObjectFinder: stop requested")
        self._finish()
        return "Stopped."

    def _set_goal(self, goal: PoseStamped) -> None:
        try:
            self._navigation.set_goal(goal)
        except Exception:
            self._give_up()
            raise

    def _give_up(self) -> None:
        # Send no more goals, even if this fails.
        self._turning = True
        self._navigation.cancel_goal(reason="ObjectFinder: planner did not answer")
        self._finish("The walk ended because the planner did not answer.")

    def _finish(self, outcome: str = "") -> None:
        if outcome:
            self.tool_update("go_to_object", outcome)
        self._going_to = None
        self._turning = False
        self.stop_tool("go_to_object")

    def _closest_first(self, name: str) -> list[Detection3D]:
        words = name.lower().split()
        matches = [
            found
            for found in self._objects
            # Ids still work after label changes.
            if _label(found) == " ".join(words) or words[-1:] == [found.id]
        ]
        robot = self._robot
        if robot is None:
            return matches
        return sorted(matches, key=lambda found: _distance(found, robot))

    def _not_found(self, name: str) -> str:
        if self._robot is None:
            return "The robot does not know where it is yet."
        known = ", ".join(sorted({_label(found) for found in self._objects}))
        return f"No {name} on the map. Known objects: {known or 'none yet'}."


def _label(found: Detection3D) -> str:
    return str(found.results[0].hypothesis.class_id)


def _name(found: Detection3D) -> str:
    """The label and id, such as chair 12."""
    return f"{_label(found)} {found.id}"


def _distance(found: Detection3D, robot: PoseStamped) -> float:
    """Distance on the ground."""
    place = found.bbox.center.position
    return math.hypot(place.x - robot.x, place.y - robot.y)


def _in_front(found: Detection3D, robot: PoseStamped) -> Vector3:
    """A spot just before the object."""
    place = found.bbox.center.position
    share = STOP_SHORT / max(_distance(found, robot), STOP_SHORT)
    ahead = Vector3(robot.x - place.x, robot.y - place.y, 0.0) * share
    return Vector3(place.x, place.y, 0.0) + ahead


def _facing(found: Detection3D, robot: PoseStamped, spot: Vector3) -> PoseStamped:
    """A goal at this spot, looking at the object."""
    place = found.bbox.center.position
    yaw = math.atan2(place.y - robot.y, place.x - robot.x)
    return PoseStamped(
        position=Vector3(spot.x, spot.y, 0.0),
        orientation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw)),
        frame_id=robot.frame_id,
    )
