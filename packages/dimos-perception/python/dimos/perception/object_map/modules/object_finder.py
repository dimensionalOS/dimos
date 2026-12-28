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
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.msgs.raw.vision_msgs.Detection3D import Detection3D
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec

MAX_LISTED = 5


class ObjectFinder(Module):
    """Finds objects on the map and walks to them."""

    placed_objects: In[Detection3DArray]
    odom: In[PoseStamped]
    goal_reached: In[Bool]

    _navigation: NavigationInterfaceSpec
    _objects: list[Detection3D] = []
    _robot: PoseStamped | None = None
    _going_to: str | None = None

    async def handle_placed_objects(self, objects: Detection3DArray) -> None:
        self._objects = objects.detections

    async def handle_odom(self, odom: PoseStamped) -> None:
        self._robot = odom

    async def handle_goal_reached(self, reached: Bool) -> None:
        if self._going_to is None:
            return
        outcome = "Arrived at" if reached.data else "Could not reach"
        self.tool_update("go_to_object", f"{outcome} {self._going_to}.")
        self._going_to = None
        self.stop_tool("go_to_object")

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
            self._going_to = None
            self.stop_tool("go_to_object")
            return self._not_found(name)
        self._going_to = _name(matches[0])
        # The planner stops at the nearest free spot.
        self._navigation.set_goal(_facing(matches[0], self._robot))
        return f"Walking to {_name(matches[0])}. Call stop_going to cancel."

    @skill
    async def stop_going(self) -> str:
        """Stop walking to an object."""
        self._going_to = None
        self._navigation.cancel_goal(reason="ObjectFinder: stop requested")
        self.stop_tool("go_to_object")
        return "Stopped."

    def _closest_first(self, name: str) -> list[Detection3D]:
        words = name.lower().split()
        matches = [
            found
            for found in self._objects
            # An id still works after a label change.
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


def _facing(found: Detection3D, robot: PoseStamped) -> PoseStamped:
    """A goal at the object, looking at it."""
    place = found.bbox.center.position
    yaw = math.atan2(place.y - robot.y, place.x - robot.x)
    return PoseStamped(
        position=Vector3(place.x, place.y, 0.0),
        orientation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw)),
        frame_id=robot.frame_id,
    )
