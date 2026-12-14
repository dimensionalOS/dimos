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

"""The arm for the live view's 3-D panel: each link's meshes as one GLB, and each link's
world pose from a joint reading."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from io import BytesIO
import threading
from typing import Any

import numpy as np
from numpy.typing import NDArray
import trimesh
import yourdfpy  # type: ignore[import-untyped]

from dimos.robot.assets.model import RobotModel

Mat = NDArray[np.float64]


class ArmScene:
    """A URDF robot's visual meshes and forward kinematics.

    Args:
        model: The robot model (the planner's: its joint names match the joint readings').
        base: The URDF root's pose in the world (4 x 4).
        tip_frame: The grasp point's frame, reported with every pose.
    """

    def __init__(self, model: RobotModel, base: Mat | None = None, tip_frame: str = "") -> None:
        loaded = model.load()
        self._urdf = yourdfpy.URDF.load(
            BytesIO(loaded.xml.encode()),
            build_scene_graph=True,
            load_meshes=True,
            build_collision_scene_graph=False,
        )
        self.root = str(self._urdf.base_link)
        self.base = np.eye(4) if base is None else np.asarray(base, dtype=np.float64)
        self.tip_frame = tip_frame
        self._lock = threading.Lock()
        self._actuated = list(self._urdf.actuated_joint_names)
        self._meshes = self._link_meshes()

    @property
    def links(self) -> list[str]:
        """Every link with a visual mesh."""
        return sorted(self._meshes)

    def glb(self, link: str) -> bytes:
        """``link``'s meshes in its own frame, as GLB."""
        return self._meshes[link]

    def _link_meshes(self) -> dict[str, bytes]:
        scene = self._urdf.scene
        self._edges: dict[str, str] = {
            child: parent for parent, child, _ in scene.graph.to_edgelist()
        }
        by_link: dict[str, list[trimesh.Trimesh]] = {}
        for node in scene.graph.nodes_geometry:
            transform, geometry = scene.graph.get(node)
            mesh = scene.geometry[geometry]
            if not isinstance(mesh, trimesh.Trimesh):
                continue
            link = self._parent_link(node)
            # The mesh's pose in its link's frame, from both poses in the root frame.
            in_link = np.linalg.inv(self._urdf.get_transform(link, self.root)) @ transform
            placed = mesh.copy()
            placed.apply_transform(in_link)
            by_link.setdefault(link, []).append(placed)
        out = {}
        for link, meshes in by_link.items():
            out[link] = trimesh.Scene(meshes).export(file_type="glb")  # type: ignore[no-untyped-call]
        return out

    def _parent_link(self, node: str) -> str:
        """The link whose frame a scene-graph geometry node hangs from."""
        links = set(self._urdf.link_map)
        edges = self._edges
        current: str = node
        while current in edges:
            current = edges[current]
            if current in links:
                return current
        return self.root

    def poses(self, positions: Mapping[str, float]) -> dict[str, list[float]]:
        """Each meshed link's world pose (row-major 4 x 4, flattened) and the grasp point's,
        at these joint positions (joints not given keep their last value)."""
        names: Sequence[str] = list(self._meshes) + ([self.tip_frame] if self.tip_frame else [])
        cfg = {name: positions[name] for name in self._actuated if name in positions}
        with self._lock:
            if cfg:
                self._urdf.update_cfg(cfg)
            return {
                name: (self.base @ self._urdf.get_transform(name, self.root)).reshape(-1).tolist()
                for name in names
            }


def joint_positions(names: Sequence[str], positions: Sequence[float]) -> dict[str, float]:
    """A joint reading's positions by URDF joint name (``arm/yam_joint1`` -> ``yam_joint1``)."""
    return {
        str(name).rsplit("/", 1)[-1]: float(value)
        for name, value in zip(names, positions, strict=False)
    }


def describe(scene: ArmScene) -> dict[str, Any]:
    """The scene's static parts for a viewer: its links and the grasp point's frame."""
    return {"root": scene.root, "links": scene.links, "tip": scene.tip_frame}
