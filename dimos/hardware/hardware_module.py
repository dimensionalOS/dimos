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

"""Hardware described by its own USD, publishing its tf and files; other hardware mounts onto its frames by name."""

import asyncio
from collections import defaultdict
from collections.abc import Callable, Iterator, Mapping
from concurrent.futures import Future
from dataclasses import dataclass
from functools import cache, cached_property
import re
import threading
import time
from typing import TYPE_CHECKING, Any, ClassVar, TypeVar, cast, get_type_hints

from pydantic import model_validator
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule
from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModule, TfModuleConfig, _DeclaredEdgesIO, mixed_in
from dimos.hardware.hardware_files import HardwareFiles
from dimos.msgs.files.File import File
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.tf.tf import TF
from dimos.protocol.tf.utils import check_frame_path
from dimos.robot.assets.model import JointDescription, TfEdge, UsdModel
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.skeleton import enforce_usd_is_skeleton

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
    from dimos.msgs.sensor_msgs.JointState import JointState

logger = setup_logger()


@dataclass(frozen=True)
class Mount:
    """A frame of a HardwareModule's USD that other hardware mounts onto, and its name; ``Robot.mounts.<name>`` gives one."""

    frame: str
    # Its role: tf calls the mount <namespace>/<name>, which is the namespace of what mounts on it.
    name: str


class Mounts:
    """Mount frames by name: ``Mounts("go2/base/lidar")`` is ``mounts.lidar``, ``Mounts(head=...)`` is ``mounts.head``."""

    def __init__(self, *frames: str, **named: str) -> None:
        self._frames: dict[str, str] = {}
        unnamed = [(frame.rpartition("/")[2], frame) for frame in frames]
        for name, frame in [*unnamed, *named.items()]:
            check_frame_path(frame, "the mount")
            check_frame_path(name, "the mount's name")
            if frame in self._frames.values():
                raise ValueError(
                    f"the mount {frame!r} is offered twice; tf names a frame once, so offer it once"
                )
            if name in self._frames:
                raise ValueError(
                    f"the mounts {self._frames[name]!r} and {frame!r} are both named {name!r}; "
                    f"name one apart, e.g. Mounts(other_{name}={frame!r})"
                )
            self._frames[name] = frame

    def __getattr__(self, name: str) -> Mount:
        if name.startswith("_"):
            raise AttributeError(name)
        if name not in self._frames:
            raise AttributeError(f"no mount {name!r}; the mounts are {sorted(self._frames)}")
        return Mount(self._frames[name], name)

    def roles(self) -> dict[str, str]:
        """Each mount's name -> its frame path, as tf_frames_local roles."""
        return dict(self._frames)

    def __iter__(self) -> Iterator[str]:
        return iter(sorted(self._frames.values()))


class HardwareModuleConfig(TfModuleConfig):
    # This hardware alone (sensors mount on with their own USD); required.
    usd: UsdModel
    # The sha256 of files usd names (path, absolute or relative to it -> sha256), declared on their prims as start() provides it (UsdModel.with_hashes).
    usd_hashes: dict[str, str] = {}
    # Check in the background that usd is a skeleton USD, holding back its files until it passes and raising if not; off saves that compute.
    check_usd_skeleton: bool = True
    # The name of the mount this sits on (set by HardwareModule.attach); None for the hardware everything mounts to.
    attached_to: str | None = None
    # The edges that never move go out once on tf_static at start, then on tf this often (0: never on tf), for whatever joins later; lower it to save bandwidth, raise it so a late listener waits less.
    static_tf_rate_hz: float = 10.0
    # The moving frames (USD prim paths, "*" matching any run, so "hand/*" is all under hand) whose joints it owns on tf, with the joints that mimic them, posing them from its own joint_state when it has one; publishes of its other moving joints are left out for another module to own; [] owns none.
    publish_dynamic_tf: list[str] = ["*"]
    # True: its tf starts at its USD's root link, the prims above it (a container) left off tf, for hardware mounted on nothing whose root link another module places (a SLAM module's estimate of a robot's body).
    tf_from_root_link: bool = False

    @model_validator(mode="after")
    def _check_roles(self) -> "HardwareModuleConfig":
        if self.tf_from_root_link and self.attached_to is not None:
            raise ValueError(
                "tf_from_root_link is for hardware mounted on nothing; a mount holds its top prim"
            )
        check_declared_tf_against_usd(vars(self))
        check_dynamic_tf_joints(self.usd, self.publish_dynamic_tf)
        check_attached_namespace(self.attached_to, (self.instance_name or "").rpartition("/")[0])
        # The parent's validator is a plain function at runtime; mypy sees pydantic's decorator proxy.
        cast("Callable[[TfModuleConfig], TfModuleConfig]", TfModuleConfig._check_roles)(self)
        return self


def _edges_above_root_link(usd: UsdModel, config: HardwareModuleConfig) -> set[tuple[str, str]]:
    """With tf_from_root_link, its USD's edges to its root link and to prims not below it (the container above), as prim pairs; else none."""
    if not config.tf_from_root_link:
        return set()
    below = f"{config.usd.root_link}/"
    return {(parent, child) for parent, child in usd.tf_edges if not child.startswith(below)}


def check_declared_tf_against_usd(
    values: Mapping[str, Any], mounts: "Mounts | None" = None
) -> None:
    """Refuse declared tf (config fields or atom kwargs) that is not its USD's frames and edges, or has global frames."""
    usd: UsdModel | None = values.get("usd")
    if usd is None:
        raise ValueError(
            "a HardwareModule needs a usd: hardware without one is not a HardwareModule"
        )
    if values.get("frame_id_prefix"):
        raise ValueError(
            "a HardwareModule's tf frames are its namespace and its USD's prim paths, so "
            "frame_id_prefix (which would name them apart from the USD) is refused; namespace "
            "the blueprint instead"
        )
    if values.get("skip_tf_checks"):
        raise ValueError(
            "a HardwareModule cannot skip_tf_checks: it publishes its USD's edges and its mount, "
            "and the check is what keeps it to those"
        )
    frames = hardware_usd(usd, values["tf_frames_local"], mounts).tf_frames
    for mount in mounts or ():
        if mount not in frames:
            raise ValueError(
                f"the mount {mount!r} is not a frame of the USD (its frames: {sorted(frames)})"
            )
    local: dict[str, str] = values["tf_frames_local"]
    for role, frame in local.items():
        if frame not in frames:
            raise ValueError(
                f"tf_frames_local[{role!r}] is {frame!r}, which is not a prim path of this "
                f"hardware's USD: set it to one of its frames ({sorted(frames)})"
            )
    if values["tf_frames_global"]:
        raise ValueError(
            f"tf_frames_global is {values['tf_frames_global']!r}, but a HardwareModule publishes "
            f"only its USD's frames and its mount; an estimate (odom, map, ...) belongs in a "
            f"separate module that is not a HardwareModule"
        )
    for role, frame in local.items():
        # A role and a prim path share the namespace on tf, as do the prim paths of what mounts here.
        if "/" in role:
            raise ValueError(
                f"tf_frames_local[{role!r}] would be called like a prim path on tf: rename the "
                f"role {role!r} to one segment without '/', e.g. {role.replace('/', '_')!r}"
            )
        if role in frames and role != frame:
            raise ValueError(
                f"tf_frames_local[{role!r}] would be called like a prim path on tf: the prim "
                f"/{role} is also a frame of this USD, so rename the role {role!r} to a name "
                f"none of its prims has"
            )
    mount_roles = mounts.roles() if mounts is not None else {}
    for name, mount in mount_roles.items():
        # What mounts there is namespaced by the mount's name, so tf has to call the mount that too.
        if name in local and local[name] != mount:
            raise ValueError(
                f"tf_frames_local[{name!r}] is {local[name]!r}, but {name!r} is the mount on "
                f"{mount!r}: rename the role {name!r}, or the mount (Mounts({name}_mount={mount!r}))"
            )
        other = next(
            (role for role, frame in local.items() if frame == mount and role != name), None
        )
        if other is not None:
            raise ValueError(
                f"tf_frames_local names the mount {mount!r} {other!r}, but it is the mount {name!r}, "
                f"which is its name on tf: remove the role {other!r}, or name the mount "
                f"Mounts({other}={mount!r})"
            )
        if name in frames and name != mount:
            raise ValueError(
                f"the mount {name!r} would be called like the prim path {name!r} on tf: name it "
                f"apart, e.g. Mounts({name}_mount={mount!r})"
            )
    usd_edges = set(hardware_usd(usd, local, mounts).tf_edges)
    for parent, child in values["tf_edges"]:
        if (local.get(parent), local.get(child)) not in usd_edges:
            raise ValueError(
                f"tf_edges holds ({parent!r}, {child!r}), which is not an edge of this hardware's "
                f"USD; a HardwareModule never publishes an estimate (odom -> base, ...), so that "
                f"belongs in a separate module that is not a HardwareModule"
            )


def _moving_joints(usd: UsdModel) -> list[JointDescription]:
    return [j for j in usd.joints if j.type not in ("fixed", "floating", "planar")]


def check_dynamic_tf_joints(usd: UsdModel, patterns: list[str]) -> None:
    """Refuse a publish_dynamic_tf entry without "*" that is not a frame one of its USD's moving joints moves."""
    moving = {j.child_link for j in _moving_joints(usd)}
    unknown = sorted(p for p in patterns if "*" not in p and p not in moving)
    if unknown:
        raise ValueError(
            f"publish_dynamic_tf names {unknown}, which are not frames its USD's moving joints "
            f"move (its moving frames: {sorted(moving)})"
        )


def dynamic_tf_joints(usd: UsdModel, patterns: list[str]) -> list[str]:
    """The moving joints whose frame a publish_dynamic_tf entry matches."""
    # "*" matches any run of characters, "/" included.
    regexes = [re.compile(".*".join(re.escape(part) for part in p.split("*"))) for p in patterns]
    return [
        j.name
        for j in _moving_joints(usd)
        if any(regex.fullmatch(j.child_link) for regex in regexes)
    ]


def dynamic_tf_edges(
    usd: UsdModel, names: list[str]
) -> tuple[set[tuple[str, str]], set[tuple[str, str]]]:
    """Its moving joints' edges as (owned, not owned): owned are the joints named and those that mimic them."""
    owned, others = set(), set()
    for j in _moving_joints(usd):
        edge = (j.parent_link, j.child_link)
        if j.name in names or (j.mimic is not None and j.mimic[0] in names):
            owned.add(edge)
        else:
            others.add(edge)
    return owned, others


def hardware_usd(
    usd: UsdModel, local: Mapping[str, str], mounts: "Mounts | None" = None
) -> UsdModel:
    """``usd`` with each prim its mounts and tf_frames_local name a tf frame too (a mount or sensor site is a plain prim)."""
    return _with_named_frames(usd, frozenset({*local.values(), *(mounts or ())}))


# One model per USD and names, so its stage is read once however often a blueprint asks.
_with_named_frames = cache(UsdModel.with_named_frames)


def hardware_frame_names(
    usd: UsdModel, local: Mapping[str, str], mounts: "Mounts | None" = None
) -> dict[str, str]:
    """Each of the USD's tf frames -> its name on tf: its mount's name, else the first tf_frames_local role naming it, else its prim path."""
    names = {frame: frame for frame in hardware_usd(usd, local, mounts).tf_frames}
    named: set[str] = set()
    for role, frame in [*(mounts.roles() if mounts is not None else {}).items(), *local.items()]:
        if frame not in named:
            names[frame] = role
            named.add(frame)
    return names


def hardware_frame_ids(
    usd: UsdModel, local: Mapping[str, str], namespace: str, mounts: "Mounts | None" = None
) -> dict[str, str]:
    """Each USD frame path, mount name and role -> its tf frame id: the frame's name under ``namespace``."""
    names = hardware_frame_names(usd, local, mounts)
    roles = {
        role: names[frame]
        for role, frame in [*(mounts.roles() if mounts is not None else {}).items(), *local.items()]
    }
    return {
        key: f"{namespace}/{name}" if namespace else name
        for key, name in {**names, **roles}.items()
    }


def check_attached_namespace(attached_to: str | None, namespace: str) -> None:
    """Refuse a mounted HardwareModule that is not under its mount's namespace."""
    if attached_to is not None and namespace.rpartition("/")[2] != attached_to:
        raise ValueError(
            f"attached_to is {attached_to!r} but the namespace is {namespace!r}; a mounted "
            f"HardwareModule sits under its mount's namespace (use .attach(mount))"
        )


class HardwareModule(TfModule):
    """Hardware with its own USD, publishing only its USD's edges and its mount; one unmounted per namespace."""

    config: HardwareModuleConfig
    # Frames of this hardware's USD that other hardware can mount onto.
    mounts: ClassVar[Mounts] = Mounts()
    # A native process gets these in its launch line's hardware section, not its config.
    native_launch_fields: ClassVar[frozenset[str]] = frozenset(HardwareModuleConfig.model_fields)
    # The uri of a file this hardware provides.
    hardware_file_request: In[String]
    # The whole file (empty for one it does not provide), and root.usda whole, announced once it can answer.
    hardware_file_response: Out[File]
    # The edges that never move, once at start (not latched: only what listens then gets them).
    tf_static: Out[TFMessage]
    # Set once its files are built and its USD passed the skeleton check (or the check is off).
    _hardware_files_ready: threading.Event
    # Set on stop, so a skeleton check that finishes later announces nothing.
    _hardware_files_stopped: threading.Event

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.tf = _KeptEdgesIO(TFMessage, "tf", self)

    def _create_tfbuffer(self, port: Any) -> TF:
        return _KeptEdgesTF(
            port,
            dropped=self.tf_dropped_edge_ids,
            edges=self.tf_edge_ids,
            frames=self.tf_frames.values(),
            module_name=self.config.instance_name or type(self).__name__,
        )

    @classmethod
    def attach(cls, mount: Mount, **kwargs: Any) -> "Blueprint":
        """This hardware on ``mount`` (``Robot.mounts.<name>``), under the mount's name (``<name>/<module>``), which is the mount's tf frame."""
        if not isinstance(mount, Mount):
            raise TypeError(
                f"attach takes a mount (Robot.mounts.<name>), not {type(mount).__name__} {mount!r}"
            )
        # Its namespace is the mount's tf frame: the mount's name, under the namespace of what offers it.
        return cls.blueprint(**kwargs, attached_to=mount.name).namespace(mount.name)

    @cached_property
    def tf_frames(self) -> dict[str, str]:
        """Every role -> frame id: each USD frame (by its prim path) and each role, as its name under the namespace."""
        return hardware_frame_ids(
            self.config.usd, self.config.tf_frames_local, self.namespace, self.mounts
        )

    @classmethod
    def frame_ids_of(cls, atom: "BlueprintAtom") -> dict[str, str]:
        config = get_type_hints(cls)["config"].model_validate(atom.kwargs)
        return hardware_frame_ids(
            config.usd, config.tf_frames_local, atom.name.rpartition("/")[0], cls.mounts
        )

    @classmethod
    def edge_ids_of(cls, atom: "BlueprintAtom") -> set[tuple[str, str]]:
        config = get_type_hints(cls)["config"].model_validate(atom.kwargs)
        return cls.hardware_edge_ids(config, cls.frame_ids_of(atom), atom.name.rpartition("/")[0])

    @cached_property
    def tf_edge_ids(self) -> frozenset[tuple[str, str]]:
        """What tf and tf_static may carry, as frame ids: exactly what the blueprint's tf check is told."""
        return frozenset(self.hardware_edge_ids(self.config, self.tf_frames, self.namespace))

    @cached_property
    def tf_dropped_edge_ids(self) -> frozenset[tuple[str, str]]:
        """Its moving joints publish_dynamic_tf does not name, and with tf_from_root_link the edges above its root link: publishing them is silently skipped."""
        frames = self.tf_frames
        _, others = dynamic_tf_edges(self.tf_usd, self.dynamic_tf_joint_names(self.config))
        above = _edges_above_root_link(self.tf_usd, self.config)
        return frozenset((frames[parent], frames[child]) for parent, child in {*others, *above})

    @classmethod
    def dynamic_tf_joint_names(cls, config: HardwareModuleConfig) -> list[str]:
        """The moving joints it owns on tf: those publish_dynamic_tf matches."""
        usd = hardware_usd(config.usd, config.tf_frames_local, cls.mounts)
        return dynamic_tf_joints(usd, config.publish_dynamic_tf)

    @property
    def _posed_joint_names(self) -> list[str]:
        """The moving joints it poses from its own joint_state: the ones it owns, none without a joint_state."""
        if "joint_state" not in {**self.inputs, **self.outputs}:
            return []
        return self.dynamic_tf_joint_names(self.config)

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """The declared edges, the USD's, and the mount (namespace -> top frame), as frame ids; a subclass that publishes fewer narrows them here."""
        usd = hardware_usd(config.usd, config.tf_frames_local, cls.mounts)
        # The moving joints it does not publish belong to whatever does, not to it.
        _, others = dynamic_tf_edges(usd, cls.dynamic_tf_joint_names(config))
        # Compared as frame ids, so a declared role edge naming an unpublished joint is dropped too.
        left_out = {*others, *_edges_above_root_link(usd, config)}
        edges = {
            (frames[parent], frames[child]) for parent, child in {*config.tf_edges, *usd.tf_edges}
        } - {(frames[parent], frames[child]) for parent, child in left_out}
        if config.attached_to is not None:
            edges.add((namespace, frames[config.usd.top_frame]))
        return edges

    @staticmethod
    def blueprint_checks(atoms: "list[BlueprintAtom]") -> None:
        """Refuse a HardwareModule whose tf does not name its USD, and mounts that do not form a tree."""
        hardware = [atom for atom in atoms if issubclass(atom.module, HardwareModule)]
        for atom in hardware:
            namespace = atom.name.rpartition("/")[0]
            # Its namespace is a prefix of its USD's prim paths, so each segment must be a prim name.
            if namespace:
                check_frame_path(namespace, f"{atom.name}'s namespace")
            # Validated as the module will be, which reads a USD the blueprint config took apart back into one.
            config = get_type_hints(atom.module)["config"].model_validate(atom.kwargs)
            check_declared_tf_against_usd(
                vars(config), cast("type[HardwareModule]", atom.module).mounts
            )
            check_attached_namespace(atom.kwargs.get("attached_to"), namespace)
        _check_mount_tree(hardware)

    @rpc
    def start(self) -> None:
        super().start()
        # A native process serves its files and publishes its static and moving tf itself.
        if isinstance(self, NativeModule):
            return
        self.provide_hardware_files()
        self.publish_static_tf()
        if self._posed_joint_names:
            self.publish_dynamic_tf()

    def publish_dynamic_tf(self) -> None:
        """Pose the moving joints publish_dynamic_tf matches (and their mimics) from each of its own joint_state readings and publish them on tf, stamped with the reading's time; start() does this when it has a joint_state and matches any."""
        joint_state = cast(
            "In[JointState] | Out[JointState]", {**self.inputs, **self.outputs}["joint_state"]
        )
        prefix = f"{self.namespace}/" if self.namespace else ""
        usd = self.tf_usd
        owned, _ = dynamic_tf_edges(usd, self.dynamic_tf_joint_names(self.config))
        moving = [j for j in _moving_joints(usd) if (j.parent_link, j.child_link) in owned]

        def publish(reading: "JointState") -> None:
            positions = {
                name.removeprefix(prefix): position
                for name, position in zip(reading.name, reading.position, strict=False)
            }
            # Only the joints this reading names, and the ones that follow them: a reading of the gripper alone leaves the arm be; a follower moves only with its leader.
            named = {
                (j.parent_link, j.child_link)
                for j in moving
                if (j.name if j.mimic is None else j.mimic[0]) in positions
            }
            moved = [e for e in usd.moving_transforms(positions) if (e.parent, e.child) in named]
            if moved:
                self.tfbuffer.publish(*self._usd_edges_as_namespaced_transforms(moved, reading.ts))

        self.register_disposable(Disposable(joint_state.subscribe(publish)))

    def native_launch_section(self) -> dict[str, Any]:
        """A native process's hardware section (Rust ``HARDWARE_MODULE`` beside ``TF_MODULE`` in ``#[module(traits(...))]``): what it reads its USD from, and how it publishes and checks it; its frame ids are in the tf section."""
        config = self.config
        return {
            # The tf section as TfModule sends it, plus the edges its Rust tf leaves out.
            "tf": {
                **TfModule.native_launch_section(self)["tf"],
                "dropped_edges": sorted(self.tf_dropped_edge_ids),
            },
            "hardware": {
                "usd": config.usd.usd,
                "asset_root": None
                if config.usd.asset_root is None
                else str(config.usd.asset_root.absolute()),
                "usd_hashes": config.usd_hashes,
                "check_usd_skeleton": config.check_usd_skeleton,
                "static_tf_rate_hz": config.static_tf_rate_hz,
                "namespace": self.namespace,
                "attached_to": config.attached_to,
                # In declaration order: the first role or mount naming a frame is its name on tf.
                "tf_frames_local": list(config.tf_frames_local.items()),
                "mounts": list(self.mounts.roles().items()),
                # The moving joints publish_dynamic_tf matches, so the process never matches patterns itself.
                "dynamic_tf_joints": self._posed_joint_names,
            },
        }

    def publish_static_tf(self) -> None:
        """Publish the edges that never move once on tf_static, then on tf at static_tf_rate_hz; start() does this."""
        if not self._static_edges:
            return
        self.tf_static.publish(TFMessage(*self.static_transforms(ts=time.time())))
        if self.config.static_tf_rate_hz > 0:
            republishing = self.spawn(self._republish_static_tf())
            self.register_disposable(Disposable(republishing.cancel))

    async def _republish_static_tf(self) -> None:
        while True:
            self.tfbuffer.publish(*self.static_transforms(ts=time.time()))
            await asyncio.sleep(1 / self.config.static_tf_rate_hz)

    def provide_hardware_files(self) -> None:
        """Answer hardware_file_request and announce root.usda once its USD passes the skeleton check, which runs in the background; start() does this once its streams are wired."""
        self._hardware_files_ready = threading.Event()
        self._hardware_files_stopped = threading.Event()
        self.register_disposable(Disposable(self._hardware_files_stopped.set))
        self.register_disposable(
            Disposable(self.hardware_file_request.subscribe(self._on_hardware_file_request))
        )
        if not self.config.check_usd_skeleton:
            self._announce_hardware_files()
            return
        checked = enforce_usd_is_skeleton(self._base_usd, self._refuse_usd)
        checked.add_done_callback(self._on_usd_checked)

    def _refuse_usd(self, report: str) -> None:
        error = ValueError(
            f"{self.config.instance_name or self.name}'s USD must be fixed, since what it "
            f"provides could not be trusted:\n{report}"
        )
        # Raised on the check's own thread, so logged too.
        logger.error(str(error))
        raise error

    def _on_usd_checked(self, checked: Future[list[str]]) -> None:
        # Without pxr nothing is checked or provided, which an empty reply for root.usda says.
        if not isinstance(checked.exception(), ImportError) and checked.result():
            return
        try:
            self._announce_hardware_files()
        except Exception:
            # Raised on the check's own thread, so logged too.
            logger.error(
                f"{self.config.instance_name or self.name} cannot provide its files", exc_info=True
            )
            raise

    def _announce_hardware_files(self) -> None:
        """Build what this hardware provides, then answer requests and announce root.usda."""
        try:
            files: HardwareFiles | None = self._hardware_files
        except ImportError as error:
            logger.warning(f"{self.config.instance_name} provides no hardware files: {error}")
            files = None
        if self._hardware_files_stopped.is_set():
            return
        self._hardware_files_ready.set()
        if files is not None:
            self.hardware_file_response.publish(files.announcement())

    @cached_property
    def _base_usd(self) -> UsdModel:
        """Its USD as provided and checked: with usd_hashes declared on their prims, if any are given."""
        usd = self.config.usd
        return usd.with_hashes(self.config.usd_hashes) if self.config.usd_hashes else usd

    @cached_property
    def _hardware_files(self) -> HardwareFiles:
        from dimos.utils.usd_utils.assets import resolve_usd_assets
        from dimos.utils.usd_utils.frames import usd_with_frame_names
        from dimos.utils.usd_utils.layers import usd_under_namespace

        # Its prims under /<namespace> and files as paths on this machine; HardwareFiles makes them relative to provide them.
        source = self.config.usd.source_path
        root = str(source.absolute().parent) if source is not None else ""
        names = hardware_frame_names(self.config.usd, self.config.tf_frames_local, self.mounts)
        named = usd_with_frame_names(
            resolve_usd_assets(self._base_usd.usd, root),
            self.namespace,
            {frame: self.tf_frames[frame] for frame, name in names.items() if name != frame},
            root or None,
        )
        usd = usd_under_namespace(named, self.namespace, root or None)
        return HardwareFiles(usd)

    def _on_hardware_file_request(self, request: String) -> None:
        # Unanswered until its USD passed the check: an asker then gets root.usda from the announcement.
        if not self._hardware_files_ready.is_set():
            return
        # Answered on the request stream's own thread, so a burst (one per mesh) is never coalesced.
        try:
            files = self._hardware_files
        except ImportError:
            # Empty: what this module cannot provide here.
            self.hardware_file_response.publish(File(request.data, b""))
            return
        self.hardware_file_response.publish(files.reply(request.data))

    @cached_property
    def tf_usd(self) -> UsdModel:
        """Its USD, with the prims its mounts and tf_frames_local name as tf frames."""
        return hardware_usd(self.config.usd, self.config.tf_frames_local, self.mounts)

    @property
    def attach_frame(self) -> str:
        """The frame the mount holds this hardware by: its USD's top prim, whose path-parent the mount is."""
        return self.tf_frames[self.config.usd.top_frame]

    def static_transforms(self, ts: float | None = None) -> list[Transform]:
        """The edges that never move (the USD's static ones and the mount), stamped ``ts``."""
        return [
            Transform(
                translation=edge.translation,
                rotation=edge.rotation,
                ts=ts,
                frame_id=edge.frame_id,
                child_frame_id=edge.child_frame_id,
            )
            for edge in self._static_edges
        ]

    def _usd_edges_as_namespaced_transforms(
        self, edges: "list[TfEdge]", ts: float | None
    ) -> list[Transform]:
        """The USD's ``edges`` as Transforms stamped ``ts``, between this hardware's tf frame ids (its namespace in front)."""
        return [
            Transform(
                translation=Vector3(*edge.translation),
                rotation=Quaternion(*edge.rotation),
                ts=ts,
                frame_id=self.tf_frames[edge.parent],
                child_frame_id=self.tf_frames[edge.child],
            )
            for edge in edges
        ]

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The USD's static edges and the mount, worked out once and only restamped; a subclass may narrow them."""
        above = _edges_above_root_link(self.tf_usd, self.config)
        transforms = self._usd_edges_as_namespaced_transforms(
            [e for e in self.tf_usd.static_transforms() if (e.parent, e.child) not in above], None
        )
        if self.config.attached_to is not None:
            from dimos.utils.usd_utils.frames import usd_frame_pose

            usd = self.config.usd
            transforms.append(
                Transform.from_matrix(
                    # The top prim's own transform, which its USD keeps when moved under the mount.
                    usd_frame_pose(usd.usd, usd.top_frame, usd.asset_root),
                    frame_id=self.namespace,
                    child_frame_id=self.attach_frame,
                )
            )
        return transforms


_NativeClass = TypeVar("_NativeClass", bound=type[NativeModule])


class _KeptEdgesIO(_DeclaredEdgesIO):
    """A HardwareModule's ``tf`` port: the moving joints publish_dynamic_tf does not name are left out, silently."""

    owner: "HardwareModule"

    def publish(self, msg: TFMessage) -> None:
        dropped = self.owner.tf_dropped_edge_ids
        kept = [t for t in msg.transforms if (t.frame_id, t.child_frame_id) not in dropped]
        if kept:
            super().publish(msg if len(kept) == len(msg.transforms) else TFMessage(*kept))


class _KeptEdgesTF(TF):
    """A HardwareModule's ``tfbuffer``: it leaves out the same edges as its ``tf`` port."""

    def __init__(self, *args: Any, dropped: frozenset[tuple[str, str]], **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._dropped = dropped

    def publish(self, *transforms: Transform) -> None:
        kept = [t for t in transforms if (t.frame_id, t.child_frame_id) not in self._dropped]
        if kept:
            super().publish(*kept)


def native_hardware_module(cls: _NativeClass) -> _NativeClass:
    """Make a NativeModule a HardwareModule: its process reads its USD, serves its files and publishes its static tf (Rust ``HARDWARE_MODULE`` beside ``TF_MODULE`` in ``#[module(traits(...))]``)."""
    return mixed_in(cls, HardwareModule, HardwareModuleConfig)


def _check_mount_tree(hardware: "list[BlueprintAtom]") -> None:
    """Refuse a mount no other HardwareModule offers under its real namespace, and two HardwareModules answering on one namespace."""
    by_namespace: dict[str, list[str]] = defaultdict(list)
    offered_by: dict[str, list[str]] = defaultdict(list)
    for atom in hardware:
        namespace = atom.name.rpartition("/")[0]
        by_namespace[namespace].append(atom.name)
        for name in cast("type[HardwareModule]", atom.module).mounts.roles():
            offered_by[f"{namespace}/{name}" if namespace else name].append(atom.name)
    errors = [
        f"    - {namespace or 'the top level'} holds {', '.join(sorted(names))}, whose "
        f"hardware_file streams would answer each other's requests"
        for namespace, names in sorted(by_namespace.items())
        if len(names) > 1
    ]
    errors += [
        f"    - '{frame}' is offered by several HardwareModules: {', '.join(sorted(names))}"
        for frame, names in sorted(offered_by.items())
        if len(names) > 1
    ]
    for atom in sorted(hardware, key=lambda atom: atom.name):
        if atom.kwargs.get("attached_to") is None:
            continue
        # A mounted module sits on the frame named by its namespace (attached_to).
        frame = atom.name.rpartition("/")[0]
        if frame not in offered_by:
            errors.append(
                f"    - {atom.name} is mounted on '{frame}', which no other HardwareModule in the "
                f"blueprint offers (is it namespaced apart from the hardware it mounts on?)"
            )
    if errors:
        offered = ", ".join(f"'{frame}'" for frame in sorted(offered_by)) or "none"
        raise ValueError(
            "\n".join(
                [
                    "Blueprint cannot start: its HardwareModules' mounts do not form a tree "
                    f"(mount frames offered: {offered}).",
                    *errors,
                ]
            )
        )
