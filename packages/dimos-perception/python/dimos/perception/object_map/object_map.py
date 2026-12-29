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

from collections import Counter, deque
from dataclasses import dataclass, field
from itertools import count

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.perception.object_map.map_correction import SMALLEST_MOVE, MapCorrection
from dimos.perception.object_map.placement import BoundingBox
from dimos.perception.object_map.yaw import mean_yaw

SAME_OBJECT = 0.6  # meters
SAME_BOX = 0.6  # overlap, from 0 to 1
MAX_SIGHTINGS = 50
MAX_PHOTOS = 1000

BoxesByPhoto = dict[float, list[BoundingBox]]


@dataclass(eq=False)
class Sighting:
    """One detection in one photo."""

    ts: float
    label: str
    score: float
    box: BoundingBox
    world_to_optical: Transform
    placed: bool = False
    changed: bool = False
    correction: NDArray[np.float64] = field(init=False)
    seen_points: NDArray[np.float64] = field(init=False)
    seen_yaw: float = field(init=False)
    points: NDArray[np.float64] = field(init=False)
    yaw: float = field(init=False)
    center: NDArray[np.float64] = field(init=False)

    def place(self, points: NDArray[np.float64], yaw: float) -> None:
        self.placed = True
        self.seen_points = points
        self.seen_yaw = yaw
        self._apply(np.eye(4))

    def move(self, correction: NDArray[np.float64]) -> None:
        """Shift along with the map."""
        if np.abs(correction - self.correction).max() > SMALLEST_MOVE:
            self._apply(correction)

    def _apply(self, correction: NDArray[np.float64]) -> None:
        self.changed = True
        self.correction = correction
        self.points = self.seen_points @ correction[:3, :3].T + correction[:3, 3]
        self.yaw = self.seen_yaw + float(np.arctan2(correction[1, 0], correction[0, 0]))
        self.center = (self.points.min(axis=0) + self.points.max(axis=0)) / 2


class MapObject:
    """One real object, seen in many photos."""

    def __init__(self, object_id: int, first: Sighting) -> None:
        self.id = object_id
        self.sightings: deque[Sighting] = deque(maxlen=MAX_SIGHTINGS)
        # Kept even after old sightings are gone.
        self.boxes: BoxesByPhoto = {}
        self.add(first)

    def refresh(self) -> None:
        """Agree on one label and one box."""
        while len(self.boxes) > MAX_PHOTOS:
            del self.boxes[min(self.boxes)]
        for sighting in self.sightings:
            sighting.changed = False
        self.label = Counter(seen.label for seen in self.sightings).most_common(1)[0][0]
        self.score = max(seen.score for seen in self.sightings if seen.label == self.label)
        self.yaw = mean_yaw([seen.yaw for seen in self.sightings])
        turn = Rotation.from_euler("z", self.yaw).as_matrix()
        turned = [seen.points @ turn for seen in self.sightings]
        low = np.array([points.min(axis=0) for points in turned])
        high = np.array([points.max(axis=0) for points in turned])
        self.center = turn @ np.median((low + high) / 2, axis=0)
        self.size = np.median(high - low, axis=0)

    def changed(self) -> bool:
        return any(sighting.changed for sighting in self.sightings)

    def photos(self) -> int:
        """How many photos show this object."""
        return len(self.boxes)

    def add(self, sighting: Sighting) -> None:
        self.sightings.append(sighting)
        self.boxes.setdefault(sighting.ts, []).append(sighting.box)
        self.refresh()

    def join(self, other: "MapObject") -> None:
        """Become one object, with the older id."""
        self.id = min(self.id, other.id)
        both = sorted([*self.sightings, *other.sightings], key=lambda sighting: sighting.ts)
        self.sightings = deque(both, maxlen=MAX_SIGHTINGS)
        for photo, boxes in other.boxes.items():
            self.boxes.setdefault(photo, []).extend(boxes)
        self.refresh()

    def drop_strays(self) -> list[Sighting]:
        """Remove sightings that moved away."""
        self.refresh()
        strays = self._far_from(self.center)
        if len(strays) == len(self.sightings):
            # An even split keeps the oldest side.
            oldest = min(self.sightings, key=lambda sighting: sighting.ts)
            strays = self._far_from(oldest.center)
        for stray in strays:
            self.sightings.remove(stray)
            if stray.box not in self.boxes.get(stray.ts, []):
                continue
            self.boxes[stray.ts].remove(stray.box)
            if not self.boxes[stray.ts]:
                del self.boxes[stray.ts]
        if strays:
            self.refresh()
        return strays

    def _far_from(self, center: NDArray[np.float64]) -> list[Sighting]:
        return [seen for seen in self.sightings if _distance(seen.center, center) >= SAME_OBJECT]

    def could_be(self, boxes: BoxesByPhoto) -> bool:
        """Separate boxes in one photo are separate objects."""
        return all(
            _overlap(ours, theirs) >= SAME_BOX
            for photo in self.boxes.keys() & boxes.keys()
            for ours in self.boxes[photo]
            for theirs in boxes[photo]
        )


class ObjectMap:
    """Turns many sightings into one entry per object."""

    def __init__(self) -> None:
        self.objects: list[MapObject] = []
        self._ids = count()

    def clear(self) -> None:
        """Forget all objects, but never reuse an id."""
        self.objects = []

    def add(self, sighting: Sighting) -> None:
        """Join the closest object, or start a new one."""
        match = _closest(self.objects, sighting.center, {sighting.ts: [sighting.box]})
        if match is None:
            self.objects.append(MapObject(next(self._ids), sighting))
        else:
            match.add(sighting)

    def move(self, correction: MapCorrection) -> None:
        """Shift every object along with the map."""
        for found in self.objects:
            for sighting in found.sightings:
                sighting.move(correction.at(sighting.ts))
        self.refresh()

    def refresh(self) -> None:
        """Use moved sightings, and join objects that met."""
        moved = [found for found in self.objects if found.changed()]
        # Update every center before comparing any.
        strays = [stray for found in moved for stray in found.drop_strays()]
        for found in moved:
            self.objects.remove(found)
            match = _closest(self.objects, found.center, found.boxes)
            if match is None:
                self.objects.append(found)
            else:
                match.join(found)
        for sighting in strays:
            self.add(sighting)


def _closest(
    objects: list[MapObject], center: NDArray[np.float64], boxes: BoxesByPhoto
) -> MapObject | None:
    """Nearest object these boxes could belong to."""
    distances = [_distance(found.center, center) for found in objects]
    for index in sorted(range(len(objects)), key=distances.__getitem__):
        if distances[index] < SAME_OBJECT and objects[index].could_be(boxes):
            return objects[index]
    return None


def _distance(first: NDArray[np.float64], second: NDArray[np.float64]) -> float:
    """Distance on the ground."""
    return float(np.linalg.norm((first - second)[:2]))


def _overlap(first: BoundingBox, second: BoundingBox) -> float:
    """How much of the smaller box is shared."""
    width = min(first[2], second[2]) - max(first[0], second[0])
    height = min(first[3], second[3]) - max(first[1], second[1])
    if width <= 0 or height <= 0:
        return 0.0
    return width * height / min(_area(first), _area(second))


def _area(box: BoundingBox) -> float:
    return (box[2] - box[0]) * (box[3] - box[1])
