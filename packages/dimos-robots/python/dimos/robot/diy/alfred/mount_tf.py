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

"""Alfred's mount tree, read off the urdf and published onto tf.

Every sensor driver publishes only its own subtree, rooted at its own link, so
nothing connects base_link to camera_front_link or mid360_link. cuVSLAM resolves its rig
by looking up base_link -> each camera frame and places no camera at all until
every one of them resolves, so without these edges it drops every frame it is
handed.
"""

from __future__ import annotations

from xml.etree import ElementTree

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.tf.static_tf_publisher import StaticTfPublisher, StaticTfPublisherConfig
from dimos.robot.diy.alfred.config import ALFRED_URDF

CAMERA_LINKS = frozenset({"camera_front_link", "camera_back_link"})


def _fixed_edges() -> dict[str, list[Transform]]:
    """Every fixed joint of the urdf as a transform, grouped by parent link."""
    edges: dict[str, list[Transform]] = {}
    for joint in ElementTree.parse(ALFRED_URDF).getroot().findall("joint"):
        parent, child, origin = joint.find("parent"), joint.find("child"), joint.find("origin")
        if joint.attrib["type"] != "fixed" or parent is None or child is None or origin is None:
            continue
        translation = [float(value) for value in origin.attrib["xyz"].split()]
        rpy = [float(value) for value in origin.attrib["rpy"].split()]
        edges.setdefault(parent.attrib["link"], []).append(
            Transform(
                translation=Vector3(*translation),
                rotation=Quaternion.from_euler(Vector3(*rpy)),
                frame_id=parent.attrib["link"],
                child_frame_id=child.attrib["link"],
            )
        )
    return edges


def mount_transforms(root_frame: str) -> list[Transform]:
    """Every link rigidly fixed to base_link, minus the camera imager frames, rooted at root_frame.

    The camera drivers publish their own imager offsets from factory extrinsics.
    """
    edges = _fixed_edges()
    transforms = []
    reached = ["base_link"]
    while reached:
        link = reached.pop()
        if link in CAMERA_LINKS:
            continue
        for edge in edges.get(link, []):
            transforms.append(edge)
            reached.append(edge.child_frame_id)
    parent_of = {transform.child_frame_id: transform.frame_id for transform in transforms}
    if root_frame not in parent_of and root_frame not in parent_of.values():
        raise ValueError(f"{root_frame} is not a frame of the published mount tree")
    inverted = set()
    frame = root_frame
    while frame in parent_of:
        inverted.add(frame)
        frame = parent_of[frame]
    return [
        -transform if transform.child_frame_id in inverted else transform
        for transform in transforms
    ]


class AlfredMountTfConfig(StaticTfPublisherConfig):
    root_frame: str = "base_link"
    # The urdf link the Mid-360 is bolted to; change it if the urdf renames that link.
    mid360_link: str = "mid360_link"
    # The tf frame mid360_link is published as, for a Mid-360 that names its own root frame; None keeps the urdf name.
    mid360_frame: str | None = None


class AlfredMountTf(StaticTfPublisher):
    """Publishes Alfred's urdf mount tree onto tf on a fixed interval."""

    config: AlfredMountTfConfig

    def transforms(self) -> list[Transform]:
        renamed = (
            {self.config.mid360_link: self.config.mid360_frame} if self.config.mid360_frame else {}
        )
        return [
            Transform(
                translation=transform.translation,
                rotation=transform.rotation,
                frame_id=renamed.get(transform.frame_id, transform.frame_id),
                child_frame_id=renamed.get(transform.child_frame_id, transform.child_frame_id),
            )
            for transform in mount_transforms(self.config.root_frame)
        ]
