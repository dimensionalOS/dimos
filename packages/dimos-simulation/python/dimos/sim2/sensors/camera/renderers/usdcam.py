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

"""usdcam color cameras: the scene's USD (textures, lamps, sky, RenderSettings) drawn by usdcam in a worker process, through a shared pixel buffer."""

from collections.abc import Mapping
import contextlib
from dataclasses import dataclass, field
import functools
import hashlib
import json
import mmap
import os
from pathlib import Path
import shlex
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, BinaryIO, ClassVar

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.core.global_config import global_config
from dimos.core.native_module import prebuilt_native_dir, skip_build
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import RGB_BYTES, STARTUP_LOG_DECIMALS
from dimos.sim2.description import scene_revision
from dimos.sim2.sensors.camera.config import (
    LOOK_NAMESPACE,
    NO_DEPTH,
    USD_FROM_OPTICAL,
    CameraConfig,
)
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows
from dimos.utils.data import get_project_root, has_project_root, resolve_named_path
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

logger = setup_logger()

_WORKER = "sim2_usdcam"


@dataclass(frozen=True)
class _Mount:
    """Where a camera's USD Camera prim rides: a body (by index) and the frame in it, or the world (body None)."""

    body: int | None
    offset: NDArray[np.float64]


def _matrix(gf_matrix: Any) -> NDArray[np.float64]:
    """A Gf (row-vector) matrix as a column-vector 4x4, its rotation orthonormalized."""
    matrix = np.array(gf_matrix, dtype=float).T
    left, _, right = np.linalg.svd(matrix[:3, :3])
    matrix[:3, :3] = left @ right
    return matrix


def transform(
    rotation: NDArray[np.float64], translation: NDArray[np.float64]
) -> NDArray[np.float64]:
    """The homogeneous matrix (sized by ``translation``) rotating by ``rotation``, then moving by ``translation``."""
    matrix = np.eye(len(translation) + 1)
    matrix[:-1, :-1] = rotation
    matrix[:-1, -1] = translation
    return matrix


@dataclass
class UsdcamRenderer:
    """usdcam color cameras for ``CameraRenderModule(renderer=partial(UsdcamRenderer, ...))``; depth fails at load (usdcam's depth probe leaves bodies where they rest)."""

    # A USD drawn in place of what the scene's root prim references (e.g. the scene's textured original), or None.
    environment: str | None = None
    # usdcam ``Look`` fields (shadows, samples, textures, near, sun_strength, ...); the rest keep usdcam's defaults.
    look: Mapping[str, Any] = field(default_factory=dict)
    # Bake still geometry's lamp and sky light once (cached), so each frame draws only what moves lit live: usdcam's dimos:look:bake on the stage's RenderSettings.
    bake: bool = False
    # usdcam's cache cap ($USDCAM_CACHE_MAX_GB), GB; None: usdcam's. A bake is a few GB, and a cap under it bakes again on every start.
    cache_max_gb: float | None = None
    # The bake's lamps a texel keeps (dimos:look:bakeLampsPerTexel; None: usdcam's 4): 2 saves about 1 GB of RAM and of GPU memory for a barely visible change.
    bake_lamps_per_texel: int | None = None
    # The bake's light texels a metre (dimos:look:bakeTexelsPerMeter; None: usdcam's 10): 7 about halves its light pages, lamp shadows a little softer.
    bake_texels_per_meter: float | None = None
    # usdcam's contact occlusion (dimos:look:contactShadow) over what the stage and its cameras' prims declare: False off, True the stage's own; None takes the USD. Override it to compare a scene with and without.
    contact_shadows: bool | None = None
    # usdcam's reflections of the stage in shiny surfaces (None: usdcam's default, on); turn them off for a few % more fps.
    reflections: bool | None = None
    # Meters from the lens within which usdcam's contact shadows ignore what they hit (Look::contact_near, usdcam 0.2.21+; None: usdcam's 0.3); raise it for a camera whose own body reaches farther out.
    contact_near: float | None = None
    # usdcam's fisheye cube faces at this times the lens's focal length (None: usdcam's 0.8); raise it toward 1 for full detail at the faces' middles, at more pixels drawn.
    fisheye_face_scale: float | None = None
    # The worker draws a request while its caller handles the last one's images (about twice the frame rate, one frame later): render() hands back the request before. Off for a caller that needs the image of the poses it just sent (a test).
    pipelined: bool = True
    # The body each camera rides is not drawn: a camera does not see its own housing (usdcam draws faces two-sided).
    hide_camera_bodies: bool = True
    # The worker binary; None: built from this checkout with ``build_command`` (or DIMOS_NATIVE_DIR's prebuilt).
    executable: str | None = None
    build_command: str = "cargo build --release --message-format=json -p dimos-sim2-usdcam"
    # The worker's install build, which bin/native-modules builds and an AppImage ships at DIMOS_NATIVE_DIR (run from native_source_dir).
    native_build: ClassVar[str] = "nix build -L -f ../../../../native/rust dimos-sim2-usdcam"
    native_source_dir: ClassVar[str] = "packages/dimos-simulation/crates/dimos-sim2-usdcam"

    def __post_init__(self) -> None:
        self._process: subprocess.Popen[bytes] | None = None
        self._answers: BinaryIO | None = None
        self._memory: mmap.mmap | None = None
        self._images: dict[str, NDArray[np.uint8]] = {}
        self._cameras: dict[str, int] = {}
        self._mounts: list[_Mount] = []
        self._bodies: tuple[str, ...] = ()
        self._body_paths: tuple[str, ...] = ()
        self._revision = 0
        self._layout: tuple[str, ...] | None = None
        self._order: NDArray[np.intp] = np.empty(0, dtype=np.intp)
        # Set by cancel(); a renderer is made fresh for each open, so it is never cleared.
        self._cancelled = threading.Event()
        # Held while the worker starts, so cancel() either sees the worker or stops it starting.
        self._starting = threading.Lock()

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        if self._process is not None:
            raise RuntimeError("close the existing camera scene before loading another")
        frame_ids = {camera.frame_id for camera in cameras}
        if not cameras or len(frame_ids) != len(cameras) or "" in frame_ids:
            raise ValueError("cameras require distinct, nonempty frame IDs")
        if any(camera.depth for camera in cameras):
            raise ValueError(
                "the usdcam renderer draws color cameras only; render depth with MujocoRenderer"
            )
        started = time.monotonic()
        usd, bodies, mounts = self._stage(scene, cameras)
        staged = time.monotonic()
        self._bodies, self._mounts, self._revision = bodies, mounts, scene_revision(scene)
        hashed = time.monotonic()
        hidden = (
            sorted({mount.body for mount in mounts if mount.body is not None})
            if self.hide_camera_bodies
            else []
        )
        sizes = [camera.width * camera.height * RGB_BYTES for camera in cameras]
        offsets = np.cumsum([0, *sizes])
        request = {
            "usd": str(usd),
            # usdcam finds a gprim's body by prim path; draws pose them in the same order as ``bodies``.
            "bodies": list(self._body_paths),
            "hidden": hidden,
            "cameras": [
                {
                    "width": camera.width,
                    "height": camera.height,
                    "fx": camera.fx,
                    "fy": camera.fy,
                    "cx": camera.cx,
                    "cy": camera.cy,
                    "distortion_model": camera.distortion_model,
                    "distortion": list(camera.distortion),
                    "offset": int(offset),
                    "size": size,
                }
                for camera, offset, size in zip(cameras, offsets, sizes, strict=False)
            ],
            "look": self._look(),
            "cache_max_gb": self.cache_max_gb,
            "pipelined": self.pipelined,
        }
        executable = self.build()
        try:
            # An inherited descriptor needs no named shared memory and disappears with both processes.
            with tempfile.TemporaryFile() as pixels:
                pixels.truncate(sum(sizes))
                self._memory = mmap.mmap(pixels.fileno(), sum(sizes))
                for index, camera in enumerate(cameras):
                    shape = (camera.height, camera.width, RGB_BYTES)
                    self._images[camera.frame_id] = np.ndarray(
                        shape, np.uint8, self._memory, int(offsets[index])
                    )
                    self._cameras[camera.frame_id] = index
                # Answers come on their own pipe: the worker's stdout is a library's prints, sent to stderr.
                answers, answers_out = os.pipe()
                self._answers = os.fdopen(answers, "rb")
                try:
                    with self._starting:
                        # A stop during the scene's staging or the worker's build starts no worker.
                        if self._cancelled.is_set():
                            raise RuntimeError("usdcam renderer was cancelled while loading")
                        self._process = subprocess.Popen(
                            [executable, str(pixels.fileno()), str(answers_out)],
                            pass_fds=(pixels.fileno(), answers_out),
                            stdin=subprocess.PIPE,
                            # The process's own stderr descriptor: sys.stderr may be a Python object with none (a test capturing it).
                            stdout=sys.__stderr__.fileno()
                            if sys.__stderr__
                            else subprocess.DEVNULL,
                        )
                finally:
                    os.close(answers_out)
            loaded = self._ask(request)["loaded"]
            logger.info(
                "usdcam loaded the scene",
                usd=str(usd),
                stage_s=round(staged - started, STARTUP_LOG_DECIMALS),
                hash_s=round(hashed - staged, STARTUP_LOG_DECIMALS),
                worker_s=round(time.monotonic() - hashed, STARTUP_LOG_DECIMALS),
                **loaded,
            )
        except BaseException:
            self.close()
            raise

    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
        if len(set(camera_ids)) != len(camera_ids) or not set(camera_ids) <= self._images.keys():
            raise ValueError("render requests require distinct configured camera IDs")
        if self._cancelled.is_set() or self._process is None:
            raise RuntimeError("usdcam renderer is closed")
        if not camera_ids:
            return {}
        rows = self._rows(sample)
        rotations = Rotation.from_quat(rows[:, ORIENTATION]).as_matrix() if len(rows) else []
        poses = [
            transform(rotation, row[POSITION])
            for rotation, row in zip(rotations, rows, strict=True)
        ]
        views = []
        for name in camera_ids:
            # usdcam takes optical axes (+Z forward, +Y down); the prim is a USD camera (-Z forward, +Y up).
            view = self._view(name, poses)
            optical = view[:3, :3] @ USD_FROM_OPTICAL
            views.append({"eye": view[:3, 3].tolist(), "axes": optical.T.tolist()})
        request = {
            "cameras": [self._cameras[name] for name in camera_ids],
            "views": views,
            "bodies": [[row[POSITION].tolist(), row[ORIENTATION].tolist()] for row in rows],
        }
        names = list(self._cameras)
        # Pipelined, the worker answers with the cameras of the request before this one, whose images it wrote.
        drawn = [names[camera] for camera in self._ask(request)["drawn"]]
        return {name: (self._images[name].copy(), NO_DEPTH) for name in drawn}

    def _view(self, name: str, poses: list[NDArray[np.float64]]) -> NDArray[np.float64]:
        """Camera ``name``'s world-from-USD-Camera-prim pose, its bodies at ``poses`` (in the worker's body order)."""
        mount = self._mounts[self._cameras[name]]
        return mount.offset if mount.body is None else poses[mount.body] @ mount.offset

    def _rows(self, sample: WorldState) -> NDArray[np.float64]:
        """The sample's body rows in the worker's body order."""
        if sample.incremental or sample.model_revision != self._revision:
            raise ValueError("body pose sample does not match the resolved scene")
        layout = tuple(body_names(sample))
        if self._layout != layout:
            index = {name: i for i, name in enumerate(layout)}
            if index.keys() != set(self._bodies) or len(layout) != len(self._bodies):
                raise ValueError("body pose sample does not match the resolved scene")
            self._order = np.array([index[name] for name in self._bodies], dtype=np.intp)
            self._layout = layout
        rows = body_rows(sample)[self._order]
        if not (np.isfinite(rows[:, POSITION]).all() and np.isfinite(rows[:, ORIENTATION]).all()):
            raise ValueError("invalid body pose")
        return rows

    def _stage(
        self, scene: UsdModel, cameras: tuple[CameraConfig, ...]
    ) -> tuple[Path, tuple[str, ...], list[_Mount]]:
        """The USD file usdcam draws, each moving body's name (in the worker's order) and each camera's mount."""
        pxr = load_pxr()
        # Absolute, so the rewritten asset paths still resolve from the layer written elsewhere below.
        root = str(scene.asset_root.absolute()) if scene.asset_root else ""
        layer = layer_from(pxr, resolve_usd_assets(scene.usd, root), "usdcam scene", root or None)
        stage = pxr.Usd.Stage.Open(layer)
        frames = world_frame_prims(stage)
        names = {path: name for name, path in frames.items()}
        # Bodies are named as MuJoCo names them (sim2.geometry.mujoco._bind_names), so a WorldState's IDs match.
        body_paths = [
            prim.GetPath() for prim in stage.Traverse() if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
        ]
        bodies = tuple(names.get(str(path)[1:], str(path)[1:]) for path in body_paths)
        self._body_paths = tuple(str(path) for path in body_paths)
        index = {str(path): body for body, path in enumerate(body_paths)}
        _hide_colliders(pxr, stage, body_paths)
        transforms = pxr.UsdGeom.XformCache()
        mounts = [self._mount(pxr, stage, frames, index, transforms, camera) for camera in cameras]
        if self.environment is not None:
            # a path, or a dataset reference (<hash>/<name>) get_data downloads; a folder means its scene.usda
            environment = resolve_named_path(Path(self.environment).expanduser()).absolute()
            if environment.is_dir():
                environment = environment / "scene.usda"
            if not environment.is_file():
                raise FileNotFoundError(f"usdcam environment {environment} does not exist")
            top = stage.GetDefaultPrim() or next(iter(stage.GetPseudoRoot().GetChildren()), None)
            if top is None:
                raise ValueError("the scene has no root prim to draw the environment in")
            spec = layer.GetPrimAtPath(top.GetPath())
            if spec is None or not spec.referenceList.GetAddedOrExplicitItems():
                raise ValueError("the scene's root prim references no environment to replace")
            top.GetReferences().SetReferences([pxr.Sdf.Reference(str(environment))])
        if self.bake:
            # Set on the environment's RenderSettings when it replaces the scene's.
            self._set_bake(pxr, stage)
        self._set_camera_looks(pxr, stage, frames, cameras)
        text = str(layer.ExportToString())
        # Named by content and written once, so usdcam's cache (keyed by each layer's size and time) stays valid.
        digest = hashlib.sha256(text.encode()).hexdigest()
        usd = _scene_directory() / f"scene_{digest}.usda"
        if not usd.exists():
            # A file of its own, so two loads of one scene never write the same partial file.
            handle, partial = tempfile.mkstemp(dir=usd.parent, suffix=".tmp")
            with os.fdopen(handle, "w") as file:
                file.write(text)
            os.replace(partial, usd)
        return usd, bodies, mounts

    def _mount(
        self,
        pxr: Any,
        stage: Any,
        frames: dict[str, str],
        index: dict[str, int],
        transforms: Any,
        camera: CameraConfig,
    ) -> _Mount:
        """Where ``camera``'s USD Camera prim rides: the nearest moving body above it, or the world."""
        path = frames.get(camera.usd_frame_id)
        prim = stage.GetPrimAtPath("/" + path) if path else None
        if not prim or not prim.IsA(pxr.UsdGeom.Camera):
            raise ValueError(
                f"camera {camera.frame_id!r} draws from {camera.usd_frame_id!r}, which is not "
                f"a USD Camera prim of the composed scene"
            )
        projection = pxr.UsdGeom.Camera(prim).GetProjectionAttr().Get()
        if projection != pxr.UsdGeom.Tokens.perspective:
            raise ValueError(
                f"camera {camera.frame_id!r} has a {projection} projection; usdcam draws pinhole cameras only"
            )
        world = _matrix(transforms.GetLocalToWorldTransform(prim))
        carrier = prim
        while carrier and not carrier.IsPseudoRoot() and str(carrier.GetPath()) not in index:
            carrier = carrier.GetParent()
        if carrier and not carrier.IsPseudoRoot():
            rest = _matrix(transforms.GetLocalToWorldTransform(carrier))
            return _Mount(index[str(carrier.GetPath())], np.linalg.inv(rest) @ world)
        return _Mount(None, world)

    def _look(self) -> dict[str, Any]:
        """The usdcam Look the worker draws with: ``look``, with the fields this renderer sets over it."""
        look = dict(self.look)
        if self.reflections is not None:
            # An empty object is usdcam's default reflections; null is none.
            look["reflections"] = {} if self.reflections else None
        if self.fisheye_face_scale is not None:
            look["fisheye_face_scale"] = self.fisheye_face_scale
        if self.contact_near is not None:
            look["contact_near"] = self.contact_near
        return look

    def _set_camera_looks(
        self, pxr: Any, stage: Any, frames: dict[str, str], cameras: tuple[CameraConfig, ...]
    ) -> None:
        """The look settings the cameras' USD Camera prims declare (dimos:look:*), set on the stage's RenderSettings: usdcam draws one look for all of a worker's cameras, so they must agree."""
        declared: dict[str, tuple[Any, Any, str]] = {}
        for camera in cameras:
            path = frames.get(camera.usd_frame_id)
            prim = stage.GetPrimAtPath("/" + path) if path else None
            if not prim:
                continue
            for attribute in prim.GetAuthoredAttributes():
                name = attribute.GetName()
                if not name.startswith(LOOK_NAMESPACE):
                    continue
                value, kind = attribute.Get(), attribute.GetTypeName()
                if name in declared and declared[name][0] != value:
                    raise ValueError(
                        f"cameras {declared[name][2]!r} and {camera.frame_id!r} declare {name} "
                        f"{declared[name][0]} and {value}: usdcam draws one look for all of its cameras"
                    )
                declared[name] = (value, kind, camera.frame_id)
        contact = f"{LOOK_NAMESPACE}contactShadow"
        if self.contact_shadows is not None:
            declared.pop(contact, None)
        if self.contact_shadows is False:
            declared[contact] = (0.0, pxr.Sdf.ValueTypeNames.Float, "")
        if not declared:
            return
        settings = [prim for prim in stage.Traverse() if prim.GetTypeName() == "RenderSettings"]
        if not settings:
            # usdcam reads a look from a RenderSettings: one of the cameras' own when the stage has none.
            top = stage.GetDefaultPrim() or next(iter(stage.GetPseudoRoot().GetChildren()))
            settings = [
                stage.DefinePrim(top.GetPath().AppendChild("camera_look"), "RenderSettings")
            ]
        for prim in settings:
            for name, (value, kind, _) in declared.items():
                prim.CreateAttribute(name, kind, custom=True).Set(value)

    def _set_bake(self, pxr: Any, stage: Any) -> None:
        """usdcam's bake settings on every RenderSettings of the composed stage."""
        settings = [prim for prim in stage.Traverse() if prim.GetTypeName() == "RenderSettings"]
        if not settings:
            raise ValueError("usdcam's bake is set on a RenderSettings, and the scene has none")
        looks = (
            ("dimos:look:bake", pxr.Sdf.ValueTypeNames.Bool, True),
            ("dimos:look:bakeLampsPerTexel", pxr.Sdf.ValueTypeNames.Int, self.bake_lamps_per_texel),
            (
                "dimos:look:bakeTexelsPerMeter",
                pxr.Sdf.ValueTypeNames.Float,
                self.bake_texels_per_meter,
            ),
        )
        for prim in settings:
            for name, kind, value in looks:
                if value is not None:
                    prim.CreateAttribute(name, kind, custom=True).Set(value)

    def build(self) -> str:
        """The worker's path, built if need be: its module's build step calls it (``dimos --build-native run`` included), so no camera waits on the compile once the run starts."""
        if self.executable is not None:
            return self.executable
        native = prebuilt_native_dir()
        if native is not None:
            prebuilt = native / _WORKER / "bin" / _WORKER
            if not prebuilt.is_file():
                raise FileNotFoundError(f"no prebuilt {_WORKER} at {prebuilt}")
            return str(prebuilt)
        return _built_worker(self.build_command)

    def _ask(self, request: dict[str, Any]) -> dict[str, Any]:
        """The worker's answer to ``request``, waiting until it answers or exits (``cancel`` ends it)."""
        process, answers = self._process, self._answers
        if process is None or process.stdin is None or answers is None:
            raise RuntimeError("usdcam renderer is closed")
        try:
            process.stdin.write(json.dumps(request).encode() + b"\n")
            process.stdin.flush()
        except BrokenPipeError as error:
            raise RuntimeError(f"usdcam renderer exited ({process.poll()})") from error
        line = answers.readline()
        if not line:
            raise RuntimeError(f"usdcam renderer exited ({process.wait()})")
        answer: dict[str, Any] = json.loads(line)
        if not answer.get("ok"):
            raise RuntimeError(f"usdcam renderer: {answer.get('error')}")
        return answer

    def cancel(self) -> None:
        self._cancelled.set()
        with self._starting:
            process = self._process
        if process is not None and process.poll() is None:
            process.terminate()

    def close(self) -> None:
        with self._starting:
            process, self._process = self._process, None
        if process is not None:
            if process.stdin is not None:
                # A worker already gone leaves a request unsent: closing does not report it again.
                with contextlib.suppress(BrokenPipeError):
                    process.stdin.close()
            # A draw in flight is dropped rather than waited for.
            if process.poll() is None:
                process.terminate()
            process.wait()
        if self._answers is not None:
            self._answers.close()
            self._answers = None
        self._images.clear()
        self._cameras.clear()
        self._layout = None
        if self._memory is not None:
            self._memory.close()
            self._memory = None


@functools.cache
def _built_worker(build_command: str) -> str:
    """The worker ``build_command`` builds, built once a process: the build step's build serves every later load."""
    command = shlex.split(build_command)
    if not has_project_root() or shutil.which(command[0]) is None:
        raise FileNotFoundError(
            f"{_WORKER} is not built: give UsdcamRenderer(executable=...) or run it in a checkout with "
            f"{command[0]} ({build_command})"
        )
    target = get_project_root() / "target" / "release" / _WORKER
    if skip_build(target, build_native=global_config.build_native):
        return str(target)
    built = subprocess.run(
        command, cwd=get_project_root(), stdout=subprocess.PIPE, check=True, text=True
    )
    for line in built.stdout.splitlines():
        message = json.loads(line) if line.startswith("{") else {}
        if message.get("reason") == "compiler-artifact" and message["target"]["name"] == _WORKER:
            if message.get("executable"):
                return str(message["executable"])
    raise FileNotFoundError(f"{build_command!r} built no {_WORKER}")


def worker_available() -> bool:
    """Whether a UsdcamRenderer given no executable finds its worker: prebuilt beside the other native modules (an AppImage's), or built with its ``build_command`` in a checkout."""
    native = prebuilt_native_dir()
    if native is not None:
        return (native / _WORKER / "bin" / _WORKER).is_file()
    return (
        has_project_root()
        and shutil.which(shlex.split(UsdcamRenderer.build_command)[0]) is not None
    )


def _scene_directory() -> Path:
    """This user's own directory for the scene files usdcam reads: made private, and refused if someone else owns it (another user could swap a file in a shared one)."""
    directory = Path(tempfile.gettempdir()) / f"dimos_sim2_usdcam_{os.getuid()}"
    directory.mkdir(mode=stat.S_IRWXU, exist_ok=True)
    status = directory.lstat()
    if not stat.S_ISDIR(status.st_mode) or status.st_uid != os.getuid():
        raise PermissionError(f"{directory} is not a directory this user owns")
    if status.st_mode & (stat.S_IRWXG | stat.S_IRWXO):
        directory.chmod(stat.S_IRWXU)
    return directory


def _hide_colliders(pxr: Any, stage: Any, bodies: list[Any]) -> None:
    """A body's collision shapes are left undrawn where it has visual surfaces, as MuJoCo's camera leaves them (sim2.geometry.query.select_surfaces)."""
    for body in bodies:
        colliders, visuals = [], 0
        prims = iter(pxr.Usd.PrimRange(stage.GetPrimAtPath(body)))
        for prim in prims:
            if prim.GetPath() != body and prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
                prims.PruneChildren()
                continue
            if not prim.IsA(pxr.UsdGeom.Gprim):
                continue
            collision = pxr.UsdPhysics.CollisionAPI(prim)
            if (
                prim.HasAPI(pxr.UsdPhysics.CollisionAPI)
                and collision.GetCollisionEnabledAttr().Get() is not False
            ):
                colliders.append(prim)
            else:
                visuals += 1
        if visuals:
            for prim in colliders:
                pxr.UsdGeom.Imageable(prim).MakeInvisible()
