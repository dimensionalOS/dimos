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

"""A module whose tf frames are declared in its config, so a blueprint can namespace and check them."""

from collections import defaultdict, deque
from functools import cached_property
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any, ClassVar, TypeAlias, TypeVar, cast, get_type_hints

from pydantic import Field, model_validator

from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import IO
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.tf.tf import TF
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import BlueprintAtom
    from dimos.msgs.geometry_msgs.Transform import Transform

logger = setup_logger()

# A frame that belongs to one robot (base_link, lidar); it goes under the module's namespace.
TransformFrameLocal: TypeAlias = str
# A frame shared by everything in the blueprint (world, map); never prefixed.
TransformFrameGlobal: TypeAlias = str


class TfModuleConfig(ModuleConfig):
    # Role -> frame id, e.g. {"body": "base_link"}. Code reads frames from here, never from literals.
    tf_frames_local: dict[str, TransformFrameLocal] = Field(default_factory=dict)
    tf_frames_global: dict[str, TransformFrameGlobal] = Field(default_factory=dict)
    # (parent role, child role) for every edge this module publishes; its tfbuffer refuses any other.
    tf_edges: list[tuple[str, str]] = Field(default_factory=list)
    # Opt this module out of tf checks (its tfbuffer publishes any edge).
    skip_tf_checks: bool = False

    @model_validator(mode="after")
    def _check_roles(self) -> "TfModuleConfig":
        shared = sorted(self.tf_frames_local.keys() & self.tf_frames_global.keys())
        if shared:
            raise ValueError(f"tf roles {shared} are in both tf_frames_local and tf_frames_global")
        roles = self.tf_frames_local.keys() | self.tf_frames_global.keys()
        unknown = sorted({role for edge in self.tf_edges for role in edge} - roles)
        if unknown:
            raise ValueError(
                f"tf_edges use undeclared tf roles {unknown} (declared: {sorted(roles)})"
            )
        return self


_ModuleClass = TypeVar("_ModuleClass", bound=type[Module])


def mixed_in(
    cls: _ModuleClass, base: type[Module], config_base: type[ModuleConfig]
) -> _ModuleClass:
    """``cls`` with ``base`` mixed in after its own bases, under the same name (so pickling finds it); its config must already have ``config_base``'s fields."""
    config = get_type_hints(cls).get("config")
    if not (isinstance(config, type) and issubclass(config, config_base)):
        raise TypeError(
            f"{cls.__name__}'s config must subclass {config_base.__name__} to be a {base.__name__}"
        )
    if issubclass(cls, base):
        return cls
    namespace = {
        "__module__": cls.__module__,
        "__qualname__": cls.__qualname__,
        "__doc__": cls.__doc__,
    }
    return cast("_ModuleClass", type(cls.__name__, (cls, base), namespace))


def native_tf_module(cls: _ModuleClass) -> _ModuleClass:
    """Make a NativeModule a TfModule: its process gets its frames and edges in the launch line's tf section (Rust ``TF_MODULE`` in ``#[module(traits(...))]``)."""
    return mixed_in(cls, TfModule, TfModuleConfig)


class TfModule(Module):
    """Its ``tf`` port and ``tfbuffer`` publish only the edges in ``tf_edges``, unless ``skip_tf_checks``."""

    config: TfModuleConfig
    tf: IO[TFMessage]
    # A native process gets these in its launch line's tf section, not its config.
    native_launch_fields: ClassVar[frozenset[str]] = frozenset(TfModuleConfig.model_fields)

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        if not self.config.skip_tf_checks:
            self.tf = _DeclaredEdgesIO(TFMessage, "tf", self)

    def publish_tf(self, *transforms: "Transform") -> None:
        """Send ``transforms`` on tf, and into its tfbuffer if it has one: a module that only publishes keeps no tfbuffer, which would decode and hold every module's tf (a full garbage collection over the dimpi5 loop's traffic tf stalled the world 60-200 ms every 2 s)."""
        if self._tf is not None:
            self._tf.publish(*transforms)
        elif transforms:
            self.tf.publish(TFMessage(*transforms))

    def native_launch_section(self) -> dict[str, Any]:
        """A native process's tf section (Rust ``TF_MODULE`` in ``#[module(traits(...))]``): its frames, edges and whether to check them."""
        return {
            "tf": {
                "frames": self.tf_frames,
                "edges": sorted(self.tf_edge_ids),
                "skip_tf_checks": self.config.skip_tf_checks,
            }
        }

    @cached_property
    def tf_edge_ids(self) -> frozenset[tuple[str, str]]:
        """The declared edges as (parent frame id, child frame id)."""
        frames = self.tf_frames
        return frozenset((frames[parent], frames[child]) for parent, child in self.config.tf_edges)

    @cached_property
    def tf_frames(self) -> dict[str, str]:
        """Every role -> frame id, local (under the namespace) and global together."""
        return _frame_ids(self.config.tf_frames_local, self.config.tf_frames_global, self.namespace)

    @classmethod
    def frame_ids_of(cls, atom: "BlueprintAtom") -> dict[str, str]:
        """A blueprint atom's role -> frame id, as the module it builds will have them (``tf_frames``)."""
        return _frame_ids(
            atom.kwargs["tf_frames_local"],
            atom.kwargs["tf_frames_global"],
            atom.name.rpartition("/")[0],
        )

    @classmethod
    def edge_ids_of(cls, atom: "BlueprintAtom") -> set[tuple[str, str]]:
        """A blueprint atom's tf edges as frame ids, every one the module it builds will publish."""
        frames = cls.frame_ids_of(atom)
        return {(frames[parent], frames[child]) for parent, child in atom.kwargs["tf_edges"]}

    @cached_property
    def frame(self) -> SimpleNamespace:
        """Frame ids by role, local and global together: ``self.frame.body``."""
        return SimpleNamespace(**self.tf_frames)

    @staticmethod
    def blueprint_checks(atoms: "list[BlueprintAtom]") -> None:
        """Refuse declared edges giving two frames more than one path between them (a frame may have several parents); warn on an edge with two owners or several trees. Modules with skip_tf_checks are left out."""
        owners: dict[tuple[str, str], list[str]] = defaultdict(list)
        for atom in atoms:
            if not _is_checked(atom):
                continue
            for edge in cast("type[TfModule]", atom.module).edge_ids_of(atom):
                owners[edge].append(atom.name)
        if not owners:
            return

        for (parent, child), names in sorted(owners.items()):
            if len(names) > 1:
                logger.warning(
                    f"tf edge '{parent}' -> '{child}' is declared by several modules "
                    f"({', '.join(names)}); only one module should own an edge"
                )

        # Each edge joins two trees; one joining frames already connected is a second path between them.
        neighbors: dict[str, set[str]] = defaultdict(set)
        errors = []
        for (parent, child), names in sorted(owners.items()):
            path = _path_between(neighbors, parent, child)
            if path is not None:
                errors.append(
                    f"    - '{parent}' -> '{child}' (from {', '.join(names)}) is a second path between "
                    f"frames already joined by {' - '.join(repr(frame) for frame in path)}"
                )
                continue
            neighbors[parent].add(child)
            neighbors[child].add(parent)

        trees = _connected_frames(neighbors)
        if len(trees) > 1:
            children = {child for _, child in owners}
            roots = sorted(sorted(tree - children) or sorted(tree)[:1] for tree in trees)
            # Only a warning: separate robots' odometry stays disconnected until something localizes them.
            undeclared_publishers = sorted(
                atom.name
                for atom in atoms
                if not _is_checked(atom)
                and any(stream.name == "tf" and stream.direction != "in" for stream in atom.streams)
            )
            joiners = (
                f"; {', '.join(undeclared_publishers)} may join them (not checked TfModules)"
                if undeclared_publishers
                else ""
            )
            logger.warning(
                f"declared tf edges form {len(trees)} separate trees, rooted at {roots}{joiners}"
            )

        if errors:
            raise ValueError(
                "\n".join(["Blueprint cannot start because its tf tree is broken.", *errors])
            )

    def _create_tfbuffer(self, port: Any) -> TF:
        if self.config.skip_tf_checks:
            return TF(port, module_name=self.config.instance_name or type(self).__name__)
        return TF(
            port,
            edges=self.tf_edge_ids,
            frames=self.tf_frames.values(),
            module_name=self.config.instance_name or type(self).__name__,
        )


class _DeclaredEdgesIO(IO[TFMessage]):
    """A TfModule's ``tf`` port: publishing an edge outside its ``tf_edges`` raises."""

    owner: TfModule

    def publish(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            if (t.frame_id, t.child_frame_id) not in self.owner.tf_edge_ids:
                raise ValueError(
                    f"{self.owner.config.instance_name or type(self.owner).__name__} publishes undeclared tf edge ({t.frame_id!r}, {t.child_frame_id!r}); add it to tf_edges"
                )
        super().publish(msg)


def _frame_ids(local: dict[str, str], shared: dict[str, str], prefix: str) -> dict[str, str]:
    if prefix:
        local = {role: f"{prefix}/{frame}" for role, frame in local.items()}
    return {**shared, **local}


def _path_between(neighbors: dict[str, set[str]], start: str, goal: str) -> list[str] | None:
    """The frames from ``start`` to ``goal`` along ``neighbors``' edges, or None when they are not connected."""
    previous: dict[str, str | None] = {start: None}
    queue = deque([start])
    while queue:
        frame = queue.popleft()
        if frame == goal:
            path = [frame]
            while (step := previous[path[-1]]) is not None:
                path.append(step)
            return path[::-1]
        for neighbor in sorted(neighbors.get(frame, ())):
            if neighbor not in previous:
                previous[neighbor] = frame
                queue.append(neighbor)
    return None


def _connected_frames(neighbors: dict[str, set[str]]) -> list[set[str]]:
    """The frames ``neighbors`` connects, one set per tree."""
    trees: list[set[str]] = []
    for start in neighbors:
        if any(start in tree for tree in trees):
            continue
        tree, stack = {start}, [start]
        while stack:
            for neighbor in neighbors[stack.pop()] - tree:
                tree.add(neighbor)
                stack.append(neighbor)
        trees.append(tree)
    return trees


def _is_checked(atom: "BlueprintAtom") -> bool:
    return issubclass(atom.module, TfModule) and not atom.kwargs["skip_tf_checks"]
