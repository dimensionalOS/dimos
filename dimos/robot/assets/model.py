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

"""Portable robot models loaded from URDF or Xacro sources."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, replace
from functools import cached_property
import hashlib
import math
import os
from pathlib import Path
import re
from typing import TYPE_CHECKING, Annotated, NamedTuple
import xml.etree.ElementTree as ET

import numpy as np
from numpy.typing import NDArray
from pydantic import ConfigDict, Field, model_validator
from pydantic.dataclasses import dataclass as pydantic_dataclass
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.robot.assets.xacro import expand_xacro
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

Vector = tuple[float, float, float]

if TYPE_CHECKING:
    from dimos.robot.assets.joint_transforms import JointTransforms


class TfEdge(NamedTuple):
    """One parent -> child edge of a description's tf: frame paths, translation and x, y, z, w rotation."""

    parent: str
    child: str
    translation: Vector
    rotation: tuple[float, float, float, float]


@dataclass(frozen=True)
class JointDescription:
    """A joint parsed from a materialized URDF description."""

    name: str
    type: str
    parent_link: str = ""
    child_link: str = ""
    origin_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    origin_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    lower: float | None = None
    upper: float | None = None
    velocity: float | None = None
    acceleration: float | None = None
    effort: float | None = None
    # URDF's default axis is x.
    axis: tuple[float, float, float] = (1.0, 0.0, 0.0)
    # (leader joint, multiplier, offset): this joint sits at multiplier * leader + offset.
    mimic: tuple[str, float, float] | None = None

    def origin(self) -> NDArray[np.float64]:
        """The 4x4 parent -> child transform at the joint's zero (URDF rpy is extrinsic x, y, z)."""
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_euler("xyz", self.origin_rpy).as_matrix()
        transform[:3, 3] = self.origin_xyz
        return transform

    def parent_from_child(self, position: float = 0.0) -> NDArray[np.float64]:
        """The 4x4 parent -> child transform of a fixed or single-DOF joint at `position`."""
        if self.type == "fixed":
            return self.origin()
        motion = np.eye(4)
        axis = np.asarray(self.axis, dtype=np.float64) / np.linalg.norm(self.axis)
        if self.type in ("revolute", "continuous"):
            motion[:3, :3] = Rotation.from_rotvec(axis * position).as_matrix()
        elif self.type == "prismatic":
            motion[:3, 3] = axis * position
        else:
            raise ValueError(f"{self.type} joint {self.name} has no single position")
        return self.origin() @ motion


@dataclass(frozen=True)
class LoadedRobotModel:
    """Materialized model and resolved assets; in-memory roots have no source path."""

    xml: str
    source_path: Path | None
    package_paths: Mapping[str, Path]

    @cached_property
    def _topology(self) -> tuple[tuple[JointDescription, ...], str]:
        return _parse_topology(self.xml)

    @property
    def joints(self) -> tuple[JointDescription, ...]:
        """Return joints in source-document order."""
        return self._topology[0]

    @property
    def root_link(self) -> str:
        """Return the unique URDF root link, or an empty string if none exists."""
        return self._topology[1]

    def get_joint(self, name: str) -> JointDescription | None:
        """Return the named joint when it exists."""
        return next((joint for joint in self.joints if joint.name == name), None)

    def resolve_frame(self, name: str) -> tuple[str, NDArray[np.float64]]:
        """Resolve a fixed mount to its articulated ancestor and ancestor-from-frame pose.

        This is model information, independent of a running TF service or simulator.
        A movable joint ends the fixed chain. Unknown frames fail during binding.
        """
        parents = {joint.child_link: joint for joint in self.joints}
        links = {self.root_link, *parents}
        if name not in links:
            raise ValueError(f"Unknown model frame: {name}")
        transform = np.eye(4)
        visited: set[str] = set()
        while name in parents and parents[name].type == "fixed":
            if name in visited:
                raise ValueError(f"Cycle in fixed frame chain: {name}")
            visited.add(name)
            joint = parents[name]
            transform = joint.origin() @ transform
            name = joint.parent_link
        return name, transform

    def referenced_files(self) -> set[str]:
        """The full path of every file the URDF names (mesh, texture, splat, ...): any filename attribute."""
        return {
            element.attrib["filename"]
            for element in ET.fromstring(self.xml).iter()
            if "filename" in element.attrib
        }


@dataclass(frozen=True)
class UsdDescription:
    _source_path: Path | str | os.PathLike[str] | None = None
    _urdf: LoadedRobotModel | None = None
    _text: str | None = None
    _added_frames: tuple[tuple[str, str, Vector, Vector], ...] = ()

    @classmethod
    def from_file(cls, source_path: Path | str | os.PathLike[str]) -> UsdDescription:
        if Path(source_path).suffix not in _USD_SUFFIXES:
            raise ValueError(
                f"UsdDescription.from_file wants a USD file, got {str(source_path)!r}; "
                f"a URDF or Xacro source is RobotModel.from_file"
            )
        return cls(source_path)

    def with_frames(self, frames: Mapping[str, tuple[str, Vector, Vector]]) -> UsdDescription:
        added = tuple((name, parent, xyz, rpy) for name, (parent, xyz, rpy) in frames.items())
        return replace(self, _added_frames=self._added_frames + added)

    @classmethod
    def from_layer(cls, usd: str) -> UsdDescription:
        return cls(_text=usd)

    @classmethod
    def from_robot_model(cls, model: RobotModel) -> UsdDescription:
        loaded = model.load()
        return cls(loaded.source_path, loaded)

    @property
    def source_path(self) -> Path | None:
        return None if self._source_path is None else Path(self._source_path).expanduser()

    @cached_property
    def usd(self) -> str:
        return self._with_added_frames(self._layer())

    @cached_property
    def revision(self) -> str:
        """Identity of the description, independent of a client's cache directory."""
        return hashlib.sha256(self.usd.encode()).hexdigest()

    def _asset_root(self) -> Path | None:
        source = self.source_path
        return source.parent if source is not None else None

    def _with_added_frames(self, layer: str) -> str:
        if not self._added_frames:
            return layer
        from dimos.robot.assets.usd_utils.frames import usd_with_frames

        return usd_with_frames(
            layer,
            {name: (parent, xyz, rpy) for name, parent, xyz, rpy in self._added_frames},
            root=self._asset_root(),
        )

    def _layer(self) -> str:
        if self._text is not None:
            return self._text
        if self._urdf is not None:
            from dimos.robot.assets.usd_utils.from_urdf import urdf_to_usd

            return urdf_to_usd(self._urdf)
        path = self.source_path
        if path is None:
            raise ValueError(
                "a UsdDescription has neither a layer, a URDF nor a file to read one from"
            )
        if not path.is_file():
            raise FileNotFoundError(f"no USD file at {path}")
        try:
            return path.read_text()
        except UnicodeDecodeError as error:
            raise ValueError(
                f"{path} is a binary (crate) USD layer; a scene travels as text, so export "
                f"it as .usda"
            ) from error

    @cached_property
    def _poseable(self) -> LoadedRobotModel:
        from dimos.robot.assets.usd_utils.to_urdf_mask import usd_to_urdf

        source = self.source_path
        return RobotModel.from_urdf_string(
            usd_to_urdf(self.usd, root=self._asset_root()),
            asset_dir=None if source is None else source.parent,
        ).load()

    @property
    def joints(self) -> tuple[JointDescription, ...]:
        if self._urdf is None:
            return self._poseable.joints
        # The URDF knows nothing of frames added to the USD, and reading them back out of the
        # layer would mean putting the whole description through USD and back for an answer we
        # already hold: usd_with_frames welds each one exactly here.
        return self._urdf.joints + self._added_frame_joints()

    @cached_property
    def root_link(self) -> str:
        if self._urdf is not None:
            return self._urdf.root_link
        from dimos.robot.assets.usd_utils.to_urdf_mask import usd_root_link

        return usd_root_link(self.usd, self._asset_root())

    def get_joint(self, name: str) -> JointDescription | None:
        return next((joint for joint in self.joints if joint.name == name), None)

    def urdf(self) -> LoadedRobotModel | None:
        return self._urdf

    def frame_names(self) -> set[str]:
        if self._urdf is None:
            from dimos.robot.assets.usd_utils.frames import usd_frame_names

            return usd_frame_names(self.usd, self._asset_root())
        names = {self._urdf.root_link}
        for joint in (*self._urdf.joints, *self._added_frame_joints()):
            names |= {joint.name, joint.parent_link, joint.child_link}
        return names

    def _added_frame_joints(self) -> tuple[JointDescription, ...]:
        """The frames with_frames added, as the fixed joints the layer welds them on."""
        return tuple(
            JointDescription(
                name=_FixedFrame(name, parent, xyz, rpy).joint_name,
                type="fixed",
                parent_link=parent,
                child_link=name,
                origin_xyz=xyz,
                origin_rpy=rpy,
            )
            for name, parent, xyz, rpy in self._added_frames
        )

    def referenced_files(self) -> set[str]:
        if self._urdf is None:
            from dimos.robot.assets.usd_utils.assets import referenced_asset_paths

            return referenced_asset_paths(self.usd, self._asset_root())
        return self._urdf.referenced_files()

    def load(self) -> UsdDescription:
        return self


@dataclass(frozen=True)
class UsdModel:
    _source_path: Path | str | os.PathLike[str] | None = None
    _text: str | None = None
    _named_frames: tuple[str, ...] = ()
    # Set by with_hashes: the given sha256 of files (absolute path -> sha256), applied when the layer is first read.
    _hashes: tuple[tuple[str, str], ...] | None = None

    @classmethod
    def from_file(cls, source_path: Path | str | os.PathLike[str]) -> UsdModel:
        if Path(source_path).suffix not in _USD_SUFFIXES:
            raise ValueError(
                f"UsdModel.from_file wants a USD file, got {str(source_path)!r}; "
                f"a URDF or Xacro source is RobotModel.from_file"
            )
        return cls(source_path)

    def with_named_frames(self, paths: Iterable[str]) -> UsdModel:
        """This USD with each prim at ``paths`` a tf frame as well, on the nearest frame above it: a prim its hardware names, such as a mount."""
        return replace(self, _named_frames=tuple(sorted({*self._named_frames, *paths})))

    def with_hashes(self, hashes: Mapping[str, str] | None = None) -> UsdModel:
        """This USD with each prim naming files declaring their sha256 (see files_version): ``hashes`` (file path, absolute or relative to the USD -> sha256) where given, else each file's own, hashed when the layer is first read."""
        # Absolute, as the skeleton check resolves the files a layer names.
        root = (self.asset_root or Path.cwd()).absolute()
        given = {os.path.normpath(root / path): sha256 for path, sha256 in (hashes or {}).items()}
        return replace(self, _hashes=tuple(sorted({**dict(self._hashes or ()), **given}.items())))

    @classmethod
    def from_layer(
        cls, usd: str, source_path: Path | str | os.PathLike[str] | None = None
    ) -> UsdModel:
        # source_path is where the layer's relative asset paths resolve from, as for from_file.
        return cls(source_path, _text=usd)

    @property
    def source_path(self) -> Path | None:
        return None if self._source_path is None else Path(self._source_path).expanduser()

    @cached_property
    def usd(self) -> str:
        return self._layer()

    @property
    def asset_root(self) -> Path | None:
        """Where the layer's relative asset paths resolve from."""
        source = self.source_path
        return source.parent if source is not None else None

    def _layer(self) -> str:
        if self._hashes is not None:
            from dimos.utils.usd_utils.skeleton import usd_with_hashes

            return usd_with_hashes(replace(self, _hashes=None), dict(self._hashes))
        if self._text is not None:
            return self._text
        path = self.source_path
        if path is None:
            raise ValueError("a UsdModel has neither a layer nor a file to read one from")
        if not path.is_file():
            raise FileNotFoundError(f"no USD file at {path}")
        try:
            return path.read_text()
        except UnicodeDecodeError as error:
            raise ValueError(
                f"{path} is a binary (crate) USD layer; a scene travels as text, so export "
                f"it as .usda"
            ) from error

    @cached_property
    def joints(self) -> tuple[JointDescription, ...]:
        from dimos.utils.usd_utils.joints import usd_joints

        return usd_joints(self.usd, self.asset_root)

    @property
    def root_link(self) -> str:
        """The root link's frame: its prim path without the leading "/", e.g. ``go2/base``."""
        from dimos.utils.usd_utils.joints import rigid_body_root

        return rigid_body_root(self.usd, self.asset_root)

    @property
    def top_frame(self) -> str:
        """The frame of the USD's top (default) prim, which every other frame is under."""
        from dimos.utils.usd_utils.frames import usd_top_frame

        return usd_top_frame(self.usd, self.asset_root)

    @property
    def prim_edges(self) -> tuple[JointDescription, ...]:
        """The frame edges no joint makes, as fixed joints: a frame on its path-parent where its own prim transform puts it."""
        from dimos.utils.usd_utils.frames import usd_frame_edges

        # A floating or planar joint's child keeps its rest pose here; what moves it (odometry) is another parent.
        jointed = {joint.child_link for joint in self.joints if joint.type not in _UNPOSABLE}
        return tuple(
            _fixed_edge(parent, child, transform)
            for parent, child, transform in usd_frame_edges(
                self.usd, self.asset_root, self._named_frames
            )
            if child not in jointed
        )

    @cached_property
    def tf_edges(self) -> tuple[tuple[str, str], ...]:
        """Every (parent, child) edge of this description's tf, static and moving."""
        return tuple(
            (edge.parent_link, edge.child_link)
            for edge in (*self._static_joints.joints, *self._moving_joints.joints)
        )

    @cached_property
    def tf_frames(self) -> frozenset[str]:
        """Every frame of this description's tf: its frame prims, and any frame an edge names."""
        # A joint may name a frame no prim carries: the anchor usd_joints adds off a child's origin.
        return frozenset(
            {*self.frame_names(), *(frame for edge in self.tf_edges for frame in edge)}
        )

    def static_transforms(self) -> list[TfEdge]:
        """The edges that never move: fixed joints, and each frame on its path-parent where no joint holds it."""
        return self._edges_at(self._static_joints, {})

    def moving_transforms(self, positions: Mapping[str, float] | None = None) -> list[TfEdge]:
        """The edges of joints that move, at ``positions`` (by joint name; one not named sits at zero)."""
        return self._edges_at(self._moving_joints, positions or {})

    @cached_property
    def _single_position_joints(self) -> tuple[JointDescription, ...]:
        # A floating or planar joint has no single position: what moves its child (odometry) is another parent.
        return tuple(joint for joint in self.joints if joint.type not in _UNPOSABLE)

    @cached_property
    def _static_joints(self) -> JointTransforms:
        from dimos.robot.assets.joint_transforms import JointTransforms

        fixed = tuple(joint for joint in self._single_position_joints if joint.type == "fixed")
        return JointTransforms((*fixed, *self.prim_edges))

    @cached_property
    def _moving_joints(self) -> JointTransforms:
        from dimos.robot.assets.joint_transforms import JointTransforms

        # Worked out once: a robot asks for these at every tick, and only the positions change.
        return JointTransforms(
            tuple(joint for joint in self._single_position_joints if joint.type != "fixed")
        )

    @staticmethod
    def _edges_at(joints: JointTransforms, positions: Mapping[str, float]) -> list[TfEdge]:
        translations, rotations = joints.at(positions)
        return [
            TfEdge(parent, child, (x, y, z), (qx, qy, qz, qw))
            for (parent, child), (x, y, z), (qx, qy, qz, qw) in zip(
                joints.links, translations.tolist(), rotations.tolist(), strict=True
            )
        ]

    def frame_names(self) -> set[str]:
        from dimos.utils.usd_utils.frames import usd_frame_names

        return usd_frame_names(self.usd, self.asset_root, self._named_frames)


_USD_SUFFIXES = frozenset({".usd", ".usda"})
_UNPOSABLE = frozenset({"floating", "planar"})


def _fixed_edge(parent: str, child: str, transform: NDArray[np.float64]) -> JointDescription:
    """A prim edge as the fixed joint it amounts to, named for the frame it holds."""
    x, y, z = (float(value) for value in transform[:3, 3])
    roll, pitch, yaw = (
        float(value) for value in Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")
    )
    return JointDescription(
        name=child,
        type="fixed",
        parent_link=parent,
        child_link=child,
        origin_xyz=(x, y, z),
        origin_rpy=(roll, pitch, yaw),
    )


@dataclass(frozen=True)
class _FixedFrame:
    name: str
    parent: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]

    @property
    def joint_name(self) -> str:
        return f"{self.name}_joint"


@dataclass(frozen=True)
class _JointPositionLimits:
    name: str
    lower: float
    upper: float


_PLANAR_BASE_CONFIG = ConfigDict(extra="forbid", validate_default=True)
_NonEmptyString = Annotated[str, Field(min_length=1)]
_PositiveFiniteFloat = Annotated[float, Field(gt=0.0, allow_inf_nan=False)]
_PositiveVector3 = tuple[_PositiveFiniteFloat, _PositiveFiniteFloat, _PositiveFiniteFloat]


@pydantic_dataclass(frozen=True, config=_PLANAR_BASE_CONFIG)
class PlanarBaseDefinition:
    """Synthetic floor-constrained base coordinates.

    The three coordinates are ordered ``x``, ``y``, then ``yaw``. Linear
    coordinates use meters and angular coordinates use radians. Translation is
    unbounded and yaw is periodic.
    """

    velocity_limits: _PositiveVector3
    acceleration_limits: _PositiveVector3
    root_link: _NonEmptyString = "planar_base_root"
    joint_names: tuple[_NonEmptyString, _NonEmptyString, _NonEmptyString] = (
        "base/x",
        "base/y",
        "base/yaw",
    )

    @model_validator(mode="after")
    def _validate_cross_field_invariants(self) -> Self:
        if len(set(self.joint_names)) != 3:
            raise ValueError("Planar base joint names must be unique")
        return self


@dataclass(frozen=True)
class _AttachedModel:
    child: RobotModel
    parent_link: str
    joint_name: str
    prefix: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]


@dataclass(frozen=True)
class _RootModel:
    name: str
    root_link: str


@dataclass(frozen=True)
class RobotModel:
    """Lazy, immutable robot model shared by planning backends."""

    _source_path: Path | str | os.PathLike[str] | None
    _root_model: _RootModel | None = None
    # URDF content held in memory instead of a file; _asset_dir resolves its relative mesh paths
    _source_xml: str | None = None
    _asset_dir: Path | str | os.PathLike[str] | None = None
    _package_paths: tuple[tuple[str, Path | str | os.PathLike[str]], ...] = ()
    _xacro_args: tuple[tuple[str, str], ...] = ()
    _fixed_frames: tuple[_FixedFrame | _AttachedModel, ...] = ()
    _fixed_joints: tuple[str, ...] = ()
    _renamed_joints: tuple[tuple[str, str], ...] = ()
    _joint_position_limits: tuple[_JointPositionLimits, ...] = ()
    _joint_velocity_limits: tuple[tuple[str, float], ...] = ()
    _subtree_root_link: str | None = None
    _removed_joint_subtrees: tuple[str, ...] = ()
    _planar_base: PlanarBaseDefinition | None = None
    _default_joint_acceleration_limit: float | None = None
    _prefix: str = ""

    _base_model: RobotModel | None = None
    _added_joints: tuple[JointDescription, ...] = ()
    # (follower, leader, multiplier, offset) per joint that copies another.
    _mimic_joints: tuple[tuple[str, str, float, float], ...] = ()
    _mesh_path_replacements: tuple[tuple[str, str], ...] = ()

    @classmethod
    def from_file(
        cls,
        source_path: Path | str | os.PathLike[str],
        *,
        package_paths: Mapping[str, Path | str | os.PathLike[str]] | None = None,
        xacro_args: Mapping[str, str] | None = None,
    ) -> RobotModel:
        """Create a lazy model from a URDF or Xacro source."""
        return cls(
            _source_path=source_path,
            _package_paths=tuple((package_paths or {}).items()),
            _xacro_args=tuple((xacro_args or {}).items()),
        )

    @classmethod
    def from_urdf_string(
        cls,
        xml: str,
        *,
        asset_dir: Path | str | os.PathLike[str] | None = None,
        package_paths: Mapping[str, Path | str | os.PathLike[str]] | None = None,
    ) -> RobotModel:
        """Create a model from URDF content; relative mesh paths resolve against `asset_dir`."""
        return cls(
            _source_path=None,
            _source_xml=xml,
            _asset_dir=asset_dir,
            _package_paths=tuple((package_paths or {}).items()),
        )

    @classmethod
    def from_root_link(cls, root_link: str, *, name: str = "robot") -> RobotModel:
        """Create a lazy, single-link model in memory for attaching other trees.

        No source file is required. Both this model and its loaded description
        have ``source_path=None``; attached children resolve their own assets.
        """
        if not root_link.strip() or not name.strip():
            raise ValueError("Robot name and root link must be nonempty")
        return cls(_source_path=None, _root_model=_RootModel(name, root_link))

    @property
    def source_path(self) -> Path | str | os.PathLike[str] | None:
        """Return the source handle, or None for a model created from URDF content or a root link."""
        return self._source_path

    @property
    def planar_base(self) -> PlanarBaseDefinition | None:
        """Return the configured synthetic planar base, if any."""
        return self._planar_base

    def with_planar_base(self, definition: PlanarBaseDefinition) -> RobotModel:
        """Return a model whose original root moves through ``x``, ``y``, and ``yaw``."""
        if self._planar_base is not None:
            raise ValueError("Robot model already has a planar base")
        return replace(self, _planar_base=definition)

    def with_fixed_frame(
        self,
        name: str,
        parent: str,
        *,
        xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
        rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> RobotModel:
        """Return a model with an additional fixed frame."""
        return replace(
            self,
            _fixed_frames=(
                *self._fixed_frames,
                _FixedFrame(name, parent, _triple(_vector_text(xyz)), _triple(_vector_text(rpy))),
            ),
        )

    def with_prefix(self, prefix: str) -> RobotModel:
        """Namespace links and joints at materialization, after other model variants.

        Use the same resulting model for control, URDF serving and simulation.
        Mesh paths and material names are not TF identifiers and remain unchanged.
        """
        if not prefix or self._prefix:
            raise ValueError("Supply one nonempty model prefix")
        return replace(self, _prefix=prefix)

    def with_attached_model(
        self,
        model: RobotModel,
        *,
        parent_link: str,
        joint_name: str,
        prefix: str = "",
        xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
        rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> RobotModel:
        """Weld another model's root onto a link through a named fixed joint.

        Fixed frames and attachments apply in declaration order to the current
        tree; host joint transforms apply afterward. The child uses its own
        model loader. ``prefix`` namespaces child links, joints, and materials.
        ``xyz`` is in meters and ``rpy`` uses extrinsic xyz rotations in radians.
        Construction is lazy and returns a new immutable model.
        """
        if any(not name or any(c.isspace() for c in name) for name in (parent_link, joint_name)):
            raise ValueError(
                "Attachment parent link and joint name must be non-empty without whitespace"
            )
        if any(c.isspace() for c in prefix):
            raise ValueError("Attachment prefix must not contain whitespace")
        if any(
            len(vector) != 3 or not all(math.isfinite(v) for v in vector) for vector in (xyz, rpy)
        ):
            raise ValueError("Attachment xyz/rpy must each contain three finite values")
        return replace(
            self,
            _fixed_frames=(
                *self._fixed_frames,
                _AttachedModel(
                    model,
                    parent_link,
                    joint_name,
                    prefix,
                    (float(xyz[0]), float(xyz[1]), float(xyz[2])),
                    (float(rpy[0]), float(rpy[1]), float(rpy[2])),
                ),
            ),
        )

    def with_subtree_rooted_at(self, root_link: str) -> RobotModel:
        """Return a view containing an existing link and its descendants.

        This selects an existing structural subtree. It does not reverse joints
        or recompute transforms as a kinematic rerooting operation would.
        """
        if not root_link:
            raise ValueError("Subtree root link must not be empty")
        if self._subtree_root_link is not None:
            raise ValueError(f"Subtree root link is already selected: {self._subtree_root_link}")
        return replace(self, _subtree_root_link=root_link)

    def without_joint_subtrees(self, *joint_names: str) -> RobotModel:
        """Return a view without the named joints and their descendant branches."""
        if not joint_names:
            raise ValueError("At least one joint subtree must be removed")
        if any(not name for name in joint_names):
            raise ValueError("Joint subtree names must not be empty")
        requested = (*self._removed_joint_subtrees, *joint_names)
        if len(set(requested)) != len(requested):
            duplicate = next(name for name in requested if requested.count(name) > 1)
            raise ValueError(f"Joint subtree already requested for removal: {duplicate}")
        return replace(self, _removed_joint_subtrees=requested)

    def with_fixed_joints(self, *names: str) -> RobotModel:
        """Return a model with movable joints fixed at their URDF zero pose."""
        if not names:
            raise ValueError("At least one joint must be fixed")
        return replace(self, _fixed_joints=(*self._fixed_joints, *names))

    def with_renamed_joints(self, names: Mapping[str, str]) -> RobotModel:
        """Return a model view whose joints use the supplied canonical names."""
        if not names:
            raise ValueError("At least one joint rename is required")
        if any(not source or not target for source, target in names.items()):
            raise ValueError("Joint rename names must not be empty")
        return RobotModel(
            _source_path=self._source_path, _base_model=self, _renamed_joints=tuple(names.items())
        )

    def with_added_joints(self, *joints: JointDescription) -> RobotModel:
        """Add joints and their child links after loading this model's existing view."""
        if not joints:
            raise ValueError("At least one joint must be added")
        return RobotModel(_source_path=self._source_path, _base_model=self, _added_joints=joints)

    def with_mimic_joint(
        self, follower: str, leader: str, multiplier: float = 1.0, offset: float = 0.0
    ) -> RobotModel:
        """Make one joint copy another, e.g. a gripper's second finger following the first.

        The follower then sits at ``multiplier * leader + offset`` and is no
        longer driven on its own. Names are the joints as this model calls them.

        Args:
            follower: The joint that copies.
            leader: The joint it copies.
            multiplier: How far the follower moves per unit of the leader.
            offset: The follower's position when the leader is at 0, in the
                follower's unit (m or rad).
        """
        if not follower or not leader or follower == leader:
            raise ValueError("A mimic joint needs two different joint names")
        if not math.isfinite(multiplier) or not math.isfinite(offset):
            raise ValueError("Mimic multiplier and offset must be finite")
        return RobotModel(
            _source_path=self._source_path,
            _base_model=self,
            _mimic_joints=((follower, leader, float(multiplier), float(offset)),),
        )

    def with_joint_position_limits(
        self,
        name: str,
        *,
        lower: float,
        upper: float,
    ) -> RobotModel:
        """Return a model with replacement position limits for one joint."""
        if not math.isfinite(lower) or not math.isfinite(upper):
            raise ValueError("Joint position limits must be finite")
        if lower > upper:
            raise ValueError(f"Joint position limits are inverted: {lower} > {upper}")
        return replace(
            self,
            _joint_position_limits=(
                *self._joint_position_limits,
                _JointPositionLimits(name, lower, upper),
            ),
        )

    def with_joint_velocity_limits(self, limits: Mapping[str, float]) -> RobotModel:
        """Replace named joint velocity limits in every planning backend."""
        if not limits or any(not math.isfinite(value) or value <= 0 for value in limits.values()):
            raise ValueError("Joint velocity limits must be positive and finite")
        if self._renamed_joints:
            # Renamed joints only exist after the base view loads; carry the
            # limits on a view of that loaded model so they apply to the new names.
            return RobotModel(
                _source_path=self._source_path,
                _base_model=self,
                _joint_velocity_limits=tuple(limits.items()),
            )
        return replace(self, _joint_velocity_limits=(*self._joint_velocity_limits, *limits.items()))

    def with_default_joint_acceleration_limit(self, value: float) -> RobotModel:
        """Fill missing movable-joint acceleration limits during materialization."""
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError("Default joint acceleration limit must be positive and finite")
        return replace(self, _default_joint_acceleration_limit=float(value))

    def with_mesh_paths_replaced(self, old: str, new: str) -> RobotModel:
        """Return a model whose mesh files are found by replacing ``old`` with
        ``new`` in each mesh's path, e.g. ".dae" with ".stl"."""
        if not old:
            raise ValueError("The text to replace in mesh paths must not be empty")
        return replace(self, _mesh_path_replacements=(*self._mesh_path_replacements, (old, new)))

    def to_usd(self) -> UsdDescription:
        return UsdDescription.from_robot_model(self)

    def load(self) -> LoadedRobotModel:
        """Materialize and memoize the model for a backend adapter.

        Source subtree filters and the planar base run first. Fixed frames and
        model attachments then run in declaration order on the current tree.
        Joint fixes, limits, renames, and acceleration defaults run afterward.
        """
        return self._loaded

    @cached_property
    def _loaded(self) -> LoadedRobotModel:
        if self._base_model is not None:
            loaded = self._base_model.load()
            source_path, package_paths, xml = loaded.source_path, loaded.package_paths, loaded.xml
            return self._materialize(xml, source_path, package_paths)
        package_paths = _normalize_package_paths(dict(self._package_paths))
        source_path = None
        if self._source_path is not None:
            source_path = Path(os.fspath(self._source_path)).resolve()
            if source_path.suffix.lower() not in {".urdf", ".xacro"}:
                raise ValueError(
                    f"RobotModel source must reference a .urdf or .xacro file, got {source_path.name!r}"
                )
            if not source_path.exists():
                raise FileNotFoundError(f"Robot model not found: {source_path}")
            if source_path.suffix.lower() == ".xacro":
                xml = expand_xacro(source_path, package_paths, dict(self._xacro_args))
            else:
                xml = source_path.read_text()
        elif self._source_xml is not None:
            xml = self._source_xml
        elif self._root_model is not None:
            root = ET.Element("robot", name=self._root_model.name)
            ET.SubElement(root, "link", name=self._root_model.root_link)
            xml = ET.tostring(root, encoding="unicode")
        else:
            raise ValueError("RobotModel requires a source file, URDF content or root link")
        xml = _resolve_package_uris(xml, package_paths)
        return self._materialize(xml, source_path, package_paths)

    def _materialize(
        self, xml: str, source_path: Path | None, package_paths: Mapping[str, Path]
    ) -> LoadedRobotModel:
        """Apply this view's structural filters and edits to an already loaded XML."""
        if self._subtree_root_link is not None or self._removed_joint_subtrees:
            xml = _select_structural_subtree(
                xml,
                root_link=self._subtree_root_link,
                removed_joint_subtrees=self._removed_joint_subtrees,
            )
        xml = _resolve_relative_asset_paths(
            xml,
            search_directories=(
                *((source_path.parent,) if source_path is not None else ()),
                *((Path(os.fspath(self._asset_dir)),) if self._asset_dir is not None else ()),
                *package_paths.values(),
            ),
        )
        if self._mesh_path_replacements:
            xml = _replace_mesh_paths(xml, self._mesh_path_replacements)
        if self._planar_base is not None:
            xml = _add_planar_base(xml, self._planar_base)
        if self._fixed_frames:
            xml = _add_fixed_frames(xml, self._fixed_frames)
        if self._added_joints:
            xml = _add_joints(xml, self._added_joints)
        if self._fixed_joints:
            xml = _set_joints_fixed(xml, self._fixed_joints)
        if self._mimic_joints:
            xml = _set_mimic_joints(xml, self._mimic_joints)
        if self._joint_position_limits:
            xml = _set_joint_position_limits(xml, self._joint_position_limits)
        if self._joint_velocity_limits:
            xml = _set_joint_velocity_limits(xml, self._joint_velocity_limits)
        if self._renamed_joints:
            xml = _rename_joints(xml, dict(self._renamed_joints))
        if self._default_joint_acceleration_limit is not None:
            xml = _set_missing_joint_acceleration_limits(
                xml, self._default_joint_acceleration_limit
            )
        if self._prefix:
            root = ET.fromstring(xml)
            for element in root.findall("link") + root.findall("joint"):
                element.set("name", self._prefix + element.attrib["name"])
            for joint in root.findall("joint"):
                for tag, attribute in (("parent", "link"), ("child", "link"), ("mimic", "joint")):
                    reference = joint.find(tag)
                    if reference is not None:
                        reference.set(attribute, self._prefix + reference.attrib[attribute])
            xml = ET.tostring(root, encoding="unicode")

        return LoadedRobotModel(xml, source_path, package_paths)

    def __getstate__(self) -> dict[str, object]:
        """Drop the memoized model when copy.deepcopy clones a blueprint config value.

        Worker transfer goes through the CBOR codec, which sends dataclass fields only,
        so the cache never crosses that way either.
        """
        state = dict(self.__dict__)
        state.pop("_loaded", None)
        return state

    def __setstate__(self, state: dict[str, object]) -> None:
        for name, value in state.items():
            object.__setattr__(self, name, value)


def _add_joints(xml: str, joints: tuple[JointDescription, ...]) -> str:
    root = ET.fromstring(xml)
    links = {link.get("name") for link in root.findall("link")}
    names = {joint.get("name") for joint in root.findall("joint")}
    for joint in joints:
        if not joint.name or joint.name in names:
            raise ValueError(f"Joint already exists or has no name: {joint.name!r}")
        if joint.parent_link not in links:
            raise ValueError(f"Joint parent link does not exist: {joint.parent_link!r}")
        if not joint.child_link or joint.child_link in links:
            raise ValueError(
                f"Joint child link already exists or has no name: {joint.child_link!r}"
            )
        ET.SubElement(root, "link", name=joint.child_link)
        element = ET.SubElement(root, "joint", name=joint.name, type=joint.type)
        ET.SubElement(element, "parent", link=joint.parent_link)
        ET.SubElement(element, "child", link=joint.child_link)
        ET.SubElement(
            element,
            "origin",
            xyz=" ".join(map(str, joint.origin_xyz)),
            rpy=" ".join(map(str, joint.origin_rpy)),
        )
        ET.SubElement(element, "axis", xyz=" ".join(map(str, joint.axis)))
        limits = {
            name: str(value)
            for name in ("lower", "upper", "velocity", "effort", "acceleration")
            if (value := getattr(joint, name)) is not None
        }
        if limits:
            ET.SubElement(element, "limit", limits)
        if joint.mimic is not None:
            leader, multiplier, offset = joint.mimic
            ET.SubElement(
                element, "mimic", joint=leader, multiplier=str(multiplier), offset=str(offset)
            )
        links.add(joint.child_link)
        names.add(joint.name)
    return ET.tostring(root, encoding="unicode")


def _attach_model_tree(host: ET.Element, child_xml: str, mount: _AttachedModel) -> None:
    child = ET.fromstring(child_xml)
    if mount.parent_link not in {link.get("name") for link in host.findall("link")}:
        raise ValueError(f"Attachment references unknown parent link: {mount.parent_link}")
    if child.tag != "robot":
        raise ValueError("Attached model must be a URDF robot element")
    unsupported = {node.tag for node in child} - {"link", "joint", "material"}
    if unsupported:
        raise ValueError(f"Unsupported attached URDF elements: {sorted(unsupported)}")
    links = {node.get("name", "") for node in child.findall("link")}
    children: set[str] = set()
    edges: list[tuple[str, str]] = []
    for joint in child.findall("joint"):
        parent = joint.find("parent")
        tip = joint.find("child")
        if parent is None or tip is None:
            raise ValueError("Attached joints must declare parent and child links")
        if parent.get("link") not in links or tip.get("link") not in links:
            raise ValueError("Attached joint references an unknown link")
        child_link = tip.get("link", "")
        if child_link in children:
            raise ValueError("Attached links must have at most one parent")
        children.add(child_link)
        edges.append((parent.get("link", ""), child_link))
    roots = links - children
    if len(roots) != 1:
        raise ValueError("Attached model must have exactly one root link")
    child_root = next(iter(roots))
    reached = {child_root}
    while True:
        expanded = reached | {tip for parent, tip in edges if parent in reached}
        if expanded == reached:
            break
        reached = expanded
    if reached != links:
        raise ValueError("Attached model must be one connected tree")
    child_joint_names = {joint.get("name") for joint in child.findall("joint")}
    for mimic in child.findall("joint/mimic"):
        if mimic.get("joint") not in child_joint_names:
            raise ValueError("Attached mimic references an unknown joint")
    for node in child:
        for element in node.iter():
            if element.tag in {"link", "joint", "material"} and element.get("name"):
                element.set("name", mount.prefix + element.attrib["name"])
            if element.tag in {"parent", "child"} and element.get("link"):
                element.set("link", mount.prefix + element.attrib["link"])
            if element.tag == "mimic" and element.get("joint"):
                element.set("joint", mount.prefix + element.attrib["joint"])
            if element.tag in {"mesh", "texture"}:
                filename = element.get("filename", "")
                if filename.startswith("package://") or (
                    filename and not Path(filename).is_absolute() and "://" not in filename
                ):
                    raise ValueError(f"Unresolved asset in attached model: {filename!r}")
        host.append(node)
    joint = ET.SubElement(host, "joint", name=mount.joint_name, type="fixed")
    ET.SubElement(joint, "parent", link=mount.parent_link)
    ET.SubElement(joint, "child", link=mount.prefix + child_root)
    ET.SubElement(joint, "origin", xyz=_vector_text(mount.xyz), rpy=_vector_text(mount.rpy))
    for tag in ("link", "joint", "material"):
        names = [element.get("name", "") for element in host.findall(tag)]
        if any(not name for name in names) or len(names) != len(set(names)):
            raise ValueError(f"Attached {tag} names must be non-empty and unique")


def _add_planar_base(xml: str, definition: PlanarBaseDefinition) -> str:
    root = ET.fromstring(xml)
    link_names = {link.get("name") for link in root.findall("link")}
    joint_names = {joint.get("name") for joint in root.findall("joint")}
    child_links = {
        child.get("link")
        for joint in root.findall("joint")
        if (child := joint.find("child")) is not None
    }
    root_links = sorted(name for name in link_names - child_links if name is not None)
    if len(root_links) != 1:
        raise ValueError(f"Planar base requires one URDF root link, found {root_links}")

    x_link = f"{definition.root_link}_x"
    xy_link = f"{definition.root_link}_xy"
    generated_links = {definition.root_link, x_link, xy_link}
    duplicate_links = sorted(generated_links & link_names)
    if duplicate_links:
        raise ValueError(f"Planar base link names already exist: {duplicate_links}")
    duplicate_joints = sorted(set(definition.joint_names) & joint_names)
    if duplicate_joints:
        raise ValueError(f"Planar base joint names already exist: {duplicate_joints}")

    for name in (definition.root_link, x_link, xy_link):
        ET.SubElement(root, "link", {"name": name})
    links = (definition.root_link, x_link, xy_link, root_links[0])
    axes = ("1 0 0", "0 1 0", "0 0 1")
    types = ("prismatic", "prismatic", "continuous")
    for index, (name, axis, joint_type) in enumerate(
        zip(definition.joint_names, axes, types, strict=True)
    ):
        joint = ET.SubElement(root, "joint", {"name": name, "type": joint_type})
        ET.SubElement(joint, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(joint, "parent", {"link": links[index]})
        ET.SubElement(joint, "child", {"link": links[index + 1]})
        ET.SubElement(joint, "axis", {"xyz": axis})
        ET.SubElement(
            joint,
            "limit",
            {
                "effort": "1",
                "velocity": str(definition.velocity_limits[index]),
                "acceleration": str(definition.acceleration_limits[index]),
            },
        )
    return ET.tostring(root, encoding="unicode")


def _add_fixed_frames(xml: str, frames: tuple[_FixedFrame | _AttachedModel, ...]) -> str:
    root = ET.fromstring(xml)
    link_names = {link.get("name") for link in root.findall("link")}
    joint_names = {joint.get("name") for joint in root.findall("joint")}

    for frame in frames:
        if isinstance(frame, _AttachedModel):
            _attach_model_tree(root, frame.child.load().xml, frame)
            link_names = {link.get("name") for link in root.findall("link")}
            joint_names = {joint.get("name") for joint in root.findall("joint")}
            continue
        if frame.name in link_names:
            raise ValueError(f"Fixed frame link already exists: {frame.name}")
        if frame.joint_name in joint_names:
            raise ValueError(f"Fixed frame joint already exists: {frame.joint_name}")
        if frame.parent not in link_names:
            raise ValueError(
                f"Fixed frame {frame.name} references unknown parent link: {frame.parent}"
            )

        ET.SubElement(root, "link", {"name": frame.name})
        joint = ET.SubElement(root, "joint", {"name": frame.joint_name, "type": "fixed"})
        ET.SubElement(
            joint,
            "origin",
            {"xyz": _vector_text(frame.xyz), "rpy": _vector_text(frame.rpy)},
        )
        ET.SubElement(joint, "parent", {"link": frame.parent})
        ET.SubElement(joint, "child", {"link": frame.name})
        link_names.add(frame.name)
        joint_names.add(frame.joint_name)

    return ET.tostring(root, encoding="unicode")


def _select_structural_subtree(
    xml: str,
    *,
    root_link: str | None,
    removed_joint_subtrees: tuple[str, ...],
) -> str:
    root = ET.fromstring(xml)
    links = {link.get("name"): link for link in root.findall("link")}
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    if None in links or len(links) != len(root.findall("link")):
        raise ValueError("Robot model links must have unique non-empty names")
    if None in joints or len(joints) != len(root.findall("joint")):
        raise ValueError("Robot model joints must have unique non-empty names")

    topology = _parse_topology(xml)
    selected_root = root_link or topology[1]
    if selected_root not in links:
        raise ValueError(f"Subtree root link not found: {selected_root}")

    children_by_link: dict[str, list[tuple[str, str]]] = {}
    joint_children: dict[str, str] = {}
    for joint in topology[0]:
        if not joint.parent_link or not joint.child_link:
            raise ValueError(f"Joint has incomplete topology: {joint.name}")
        children_by_link.setdefault(joint.parent_link, []).append((joint.name, joint.child_link))
        joint_children[joint.name] = joint.child_link

    selected_links, selected_joints = _descendant_closure(selected_root, children_by_link)
    for joint_name in removed_joint_subtrees:
        if joint_name not in joints:
            raise ValueError(f"Joint subtree not found: {joint_name}")
        if joint_name not in selected_joints:
            raise ValueError(
                f"Joint subtree is outside selected root '{selected_root}': {joint_name}"
            )

    removed_links: set[str] = set()
    removed_joints: set[str] = set()
    for joint_name in removed_joint_subtrees:
        child_link = joint_children[joint_name]
        branch_links, branch_joints = _descendant_closure(child_link, children_by_link)
        removed_links.update(branch_links)
        removed_joints.add(joint_name)
        removed_joints.update(branch_joints)

    kept_links = selected_links - removed_links
    kept_joints = selected_joints - removed_joints
    for link in list(root.findall("link")):
        if link.get("name") not in kept_links:
            root.remove(link)
    for joint_element in list(root.findall("joint")):
        if joint_element.get("name") not in kept_joints:
            root.remove(joint_element)
    return ET.tostring(root, encoding="unicode")


def _descendant_closure(
    root_link: str,
    children_by_link: Mapping[str, list[tuple[str, str]]],
) -> tuple[set[str], set[str]]:
    links: set[str] = set()
    joints: set[str] = set()
    pending = [root_link]
    while pending:
        link_name = pending.pop()
        if link_name in links:
            raise ValueError(f"Robot model topology contains a cycle at link: {link_name}")
        links.add(link_name)
        for joint_name, child_link in children_by_link.get(link_name, []):
            joints.add(joint_name)
            pending.append(child_link)
    return links, joints


def _set_joints_fixed(xml: str, names: tuple[str, ...]) -> str:
    root = ET.fromstring(xml)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    seen: set[str] = set()
    movable_elements = {
        "axis",
        "calibration",
        "dynamics",
        "limit",
        "mimic",
        "safety_controller",
    }

    for name in names:
        if name in seen:
            raise ValueError(f"Joint already requested as fixed: {name}")
        seen.add(name)
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f"Joint not found: {name}")
        if joint.get("type") == "fixed":
            raise ValueError(f"Joint is already fixed: {name}")

        joint.set("type", "fixed")
        for element in list(joint):
            if element.tag in movable_elements:
                joint.remove(element)

    return ET.tostring(root, encoding="unicode")


def _set_mimic_joints(xml: str, mimics: tuple[tuple[str, str, float, float], ...]) -> str:
    root = ET.fromstring(xml)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    for follower, leader, multiplier, offset in mimics:
        for name in (follower, leader):
            joint = joints.get(name)
            if joint is None:
                raise ValueError(f"Joint not found: {name}")
            if joint.get("type") == "fixed":
                raise ValueError(f"Joint is fixed and cannot mimic or be mimicked: {name}")
        element = joints[follower]
        if element.find("mimic") is not None:
            raise ValueError(f"Joint already mimics another: {follower}")
        # No chains: a leader that mimics, or a follower that leads, could close a loop
        # where every joint is a follower and none is left to command.
        if joints[leader].find("mimic") is not None:
            raise ValueError(f"Joint mimics another and cannot be mimicked: {leader}")
        if any(mimic.get("joint") == follower for mimic in root.iter("mimic")):
            raise ValueError(f"Joint is mimicked and cannot mimic another: {follower}")
        ET.SubElement(
            element, "mimic", joint=leader, multiplier=str(multiplier), offset=str(offset)
        )
    return ET.tostring(root, encoding="unicode")


def _rename_joints(xml: str, names: Mapping[str, str]) -> str:
    root = ET.fromstring(xml)
    model_joints = {joint.get("name") for joint in root.findall("joint")}
    missing = sorted(set(names) - model_joints)
    if missing:
        raise ValueError(f"Joint not found: {missing[0]}")

    unchanged = model_joints - set(names)
    targets = list(names.values())
    if len(targets) != len(set(targets)) or unchanged & set(targets):
        raise ValueError("Renamed joint names must be unique in the model")

    for joint in root.findall("joint"):
        if (name := joint.get("name")) is not None and name in names:
            joint.set("name", names[name])
    for mimic in root.findall(".//mimic"):
        if (name := mimic.get("joint")) is not None and name in names:
            mimic.set("joint", names[name])
    for transmission_joint in root.findall(".//transmission/joint"):
        if (name := transmission_joint.get("name")) is not None and name in names:
            transmission_joint.set("name", names[name])
    return ET.tostring(root, encoding="unicode")


def _set_joint_position_limits(
    xml: str,
    replacements: tuple[_JointPositionLimits, ...],
) -> str:
    root = ET.fromstring(xml)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    seen: set[str] = set()
    for replacement in replacements:
        if replacement.name in seen:
            raise ValueError(f"Joint position limits already replaced: {replacement.name}")
        seen.add(replacement.name)
        joint = joints.get(replacement.name)
        if joint is None:
            raise ValueError(f"Joint not found: {replacement.name}")
        limit = joint.find("limit")
        if limit is None:
            raise ValueError(f"Joint has no position limits: {replacement.name}")
        limit.set("lower", str(replacement.lower))
        limit.set("upper", str(replacement.upper))
    return ET.tostring(root, encoding="unicode")


def _set_joint_velocity_limits(xml: str, replacements: tuple[tuple[str, float], ...]) -> str:
    root = ET.fromstring(xml)
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    seen: set[str] = set()
    for name, value in replacements:
        if name in seen:
            raise ValueError(f"Joint velocity limits already replaced: {name}")
        seen.add(name)
        joint = joints.get(name)
        if joint is None:
            raise ValueError(f"Joint not found: {name}")
        limit = joint.find("limit")
        if limit is None or joint.get("type") == "fixed":
            raise ValueError(f"Joint has no velocity limits: {name}")
        limit.set("velocity", str(value))
    return ET.tostring(root, encoding="unicode")


def _set_missing_joint_acceleration_limits(xml: str, value: float) -> str:
    root = ET.fromstring(xml)
    for joint in root.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        if limit is None:
            limit = ET.SubElement(joint, "limit")
        if limit.get("acceleration") is None:
            limit.set("acceleration", str(value))
    return ET.tostring(root, encoding="unicode")


def _parse_topology(xml: str) -> tuple[tuple[JointDescription, ...], str]:
    root = ET.fromstring(xml)
    links = [name for link in root.findall("link") if (name := link.get("name")) is not None]
    child_links: set[str] = set()
    joints: list[JointDescription] = []

    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        parent_link = parent.get("link", "") if parent is not None else ""
        child_link = child.get("link", "") if child is not None else ""
        if child_link:
            child_links.add(child_link)

        origin = joint.find("origin")
        limit = joint.find("limit")
        axis = joint.find("axis")
        mimic = joint.find("mimic")
        joints.append(
            JointDescription(
                name=joint.get("name", ""),
                type=joint.get("type", "fixed"),
                parent_link=parent_link,
                child_link=child_link,
                origin_xyz=_triple(origin.get("xyz") if origin is not None else None),
                origin_rpy=_triple(origin.get("rpy") if origin is not None else None),
                lower=_optional_float(limit, "lower"),
                upper=_optional_float(limit, "upper"),
                velocity=_optional_float(limit, "velocity"),
                acceleration=_optional_float(limit, "acceleration"),
                effort=_optional_float(limit, "effort"),
                axis=_triple(axis.get("xyz", "1 0 0")) if axis is not None else (1.0, 0.0, 0.0),
                mimic=(
                    (
                        mimic.get("joint", ""),
                        float(mimic.get("multiplier", "1")),
                        float(mimic.get("offset", "0")),
                    )
                    if mimic is not None
                    else None
                ),
            )
        )

    root_candidates = [link for link in links if link not in child_links]
    if len(root_candidates) > 1:
        logger.warning(f"Multiple root candidates: {root_candidates}; using {root_candidates[0]}")
    root_link = root_candidates[0] if root_candidates else ""
    return tuple(joints), root_link


def _optional_float(element: ET.Element | None, attribute: str) -> float | None:
    if element is None or (value := element.get(attribute)) is None:
        return None
    return float(value)


def _triple(value: str | None) -> tuple[float, float, float]:
    if value is None:
        return (0.0, 0.0, 0.0)
    parts = tuple(float(part) for part in value.split())
    if len(parts) != 3:
        raise ValueError(f"Expected 3 values, got {value!r}")
    return (parts[0], parts[1], parts[2])


def _vector_text(vector: tuple[float, float, float]) -> str:
    return " ".join(str(value) for value in vector)


def _replace_mesh_paths(xml: str, replacements: tuple[tuple[str, str], ...]) -> str:
    """Apply each (old, new) replacement, in order, to every mesh's file path.

    Raises:
        FileNotFoundError: If a replaced path names no file.
    """

    def replace_path(match: re.Match[str]) -> str:
        path = match.group(2)
        for old, new in replacements:
            path = path.replace(old, new)
        if path != match.group(2) and not Path(path).exists():
            raise FileNotFoundError(f"Mesh not found: {path} (was {match.group(2)})")
        return f"{match.group(1)}{path}{match.group(3)}"

    return re.sub(r'(<mesh\b[^>]*\bfilename=")([^"]*)(")', replace_path, xml)


def _resolve_package_uris(xml: str, package_paths: Mapping[str, Path]) -> str:
    pattern = r"""package://([^/]+)/(.+?)(["'<>\s])"""

    def replace_uri(match: re.Match[str]) -> str:
        package_name = match.group(1)
        relative_path = match.group(2)
        suffix = match.group(3)
        if package_name in package_paths:
            full_path = package_paths[package_name] / relative_path
            if full_path.exists():
                return f"{full_path}{suffix}"
            logger.warning(f"File not found: {full_path}")
        return match.group(0)

    return re.sub(pattern, replace_uri, xml)


def _resolve_relative_asset_paths(
    xml: str,
    *,
    search_directories: tuple[Path, ...],
) -> str:
    """Resolve URDF assets against the source directory and package roots."""
    root = ET.fromstring(xml)
    changed = False
    for element in (*root.findall(".//mesh"), *root.findall(".//texture")):
        filename = element.get("filename")
        if not filename or Path(filename).is_absolute() or "://" in filename:
            continue
        candidates = list(
            dict.fromkeys((directory / filename).resolve() for directory in search_directories)
        )
        matches = [candidate for candidate in candidates if candidate.exists()]
        if len(matches) == 1:
            element.set("filename", str(matches[0]))
            changed = True
        elif len(matches) > 1:
            raise ValueError(f"Ambiguous relative asset path {filename!r}: {matches}")
        else:
            logger.warning(f"Relative asset not found in {search_directories}: {filename}")
    return ET.tostring(root, encoding="unicode") if changed else xml


def _normalize_package_paths(
    package_paths: Mapping[str, Path | str | os.PathLike[str]],
) -> dict[str, Path]:
    return {
        package_name: Path(os.fspath(package_path)).resolve()
        for package_name, package_path in package_paths.items()
    }
