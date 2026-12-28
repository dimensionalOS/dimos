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
from collections.abc import Iterable
from dataclasses import dataclass, field
from itertools import count

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.perception.object_map.map_correction import MapCorrection
from dimos.perception.object_map.placement import BoundingBox
from dimos.perception.object_map.yaw import mean_yaw

SAME_OBJECT = 0.6  # meters
SAME_BOX = 0.6  # overlap, from 0 to 1
SMALLEST_MOVE = 0.001
MAX_SIGHTINGS = 50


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
        self.sightings = deque([first], maxlen=MAX_SIGHTINGS)
        self.refresh()

    def refresh(self) -> None:
        """Agree on one label and one box."""
        for sighting in self.sightings:
            sighting.changed = False
        self.label = Counter(s.label for s in self.sightings).most_common(1)[0][0]
        self.score = max(s.score for s in self.sightings if s.label == self.label)
        self.yaw = mean_yaw([s.yaw for s in self.sightings])
        turn = Rotation.from_euler("z", self.yaw).as_matrix()
        turned = [s.points @ turn for s in self.sightings]
        low = np.array([points.min(axis=0) for points in turned])
        high = np.array([points.max(axis=0) for points in turned])
        self.center = turn @ np.median((low + high) / 2, axis=0)
        self.size = np.median(high - low, axis=0)

    def absorb(self, sightings: Iterable[Sighting]) -> None:
        self.sightings.extend(sightings)
        self.refresh()

    def drop_strays(self) -> list[Sighting]:
        """Remove sightings that moved away."""
        self.refresh()
        strays = [s for s in self.sightings if _distance(s.center, self.center) >= SAME_OBJECT]
        for stray in strays:
            self.sightings.remove(stray)
        if strays and self.sightings:
            self.refresh()
        return strays

    def could_be(self, sightings: Iterable[Sighting]) -> bool:
        """Separate boxes in one photo are separate objects."""
        return all(
            ours.ts != theirs.ts or _overlap(ours.box, theirs.box) >= SAME_BOX
            for theirs in sightings
            for ours in self.sightings
        )


class ObjectMap:
    """Turns many sightings into one entry per object."""

    def __init__(self) -> None:
        self.objects: list[MapObject] = []
        self._ids = count()

    def add(self, sighting: Sighting) -> None:
        """Join the closest object, or start a new one."""
        match = _closest(self.objects, sighting.center, [sighting])
        if match is None:
            self.objects.append(MapObject(next(self._ids), sighting))
        else:
            match.absorb([sighting])

    def move(self, correction: MapCorrection) -> None:
        """Shift every object along with the map."""
        for found in self.objects:
            for sighting in found.sightings:
                sighting.move(correction.at(sighting.ts))
        self.refresh()

    def refresh(self) -> None:
        """Use moved sightings, and join objects that met."""
        strays = []
        for found in [o for o in self.objects if any(s.changed for s in o.sightings)]:
            strays += found.drop_strays()
            self.objects.remove(found)
            if not found.sightings:
                continue
            match = _closest(self.objects, found.center, found.sightings)
            if match is None:
                self.objects.append(found)
            else:
                match.absorb(found.sightings)
        for sighting in strays:
            self.add(sighting)


def _closest(
    objects: list[MapObject], center: NDArray[np.float64], sightings: Iterable[Sighting]
) -> MapObject | None:
    """Nearest object these sightings could belong to."""
    distances = [_distance(found.center, center) for found in objects]
    for distance, i in sorted(zip(distances, range(len(objects)), strict=True)):
        if distance < SAME_OBJECT and objects[i].could_be(sightings):
            return objects[i]
    return None


def _distance(a: NDArray[np.float64], b: NDArray[np.float64]) -> float:
    """Distance on the ground."""
    return float(np.linalg.norm((a - b)[:2]))


def _overlap(a: BoundingBox, b: BoundingBox) -> float:
    """How much of the smaller box is shared."""
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    if width <= 0 or height <= 0:
        return 0.0
    smaller = min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1]))
    return width * height / smaller
