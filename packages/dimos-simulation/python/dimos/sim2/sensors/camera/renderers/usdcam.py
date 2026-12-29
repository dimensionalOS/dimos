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
from dataclasses import dataclass, field
import hashlib
import json
import mmap
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
from typing import Any, BinaryIO

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.core.native_module import prebuilt_native_dir
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import RGB_BYTES
from dimos.sim2.description import scene_revision
from dimos.sim2.sensors.camera.config import USD_FROM_OPTICAL, CameraConfig
from dimos.sim2.state import ORIENTATION, POSITION, body_names, body_rows
from dimos.utils.data import get_project_root, has_project_root, resolve_named_path
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

logger = setup_logger()

_NO_DEPTH: NDArray[np.float32] = np.empty((0, 0), dtype=np.float32)
_WORKER = "sim2_usdcam"


@dataclass(frozen=True)
class _Mount:
    """Where a camera's USD Camera prim rides: a body (by index) and the frame in it, or the world (body None)."""

    body: int | None
    offset: NDArray[np.float64]


def _matrix(gf_matrix: Any) -> NDArray[np.float64]:
    """A Gf (row-vector) matrix as a column-vector 4x4, its rotation orthonormalized."""
    matrix = np.array(gf_matrix, dtype=float).T
    u, _, vt = np.linalg.svd(matrix[:3, :3])
    matrix[:3, :3] = u @ vt
    return matrix


def transform(
    rotation: NDArray[np.float64], translation: NDArray[np.float64]
) -> NDArray[np.float64]:
    """The homogeneous matrix (sized by ``translation``) rotating by ``rotation``, then moving by ``translation``."""
    matrix = np.eye(len(translation) + 1)
    matrix[:-1, :-1] = rotation
    matrix[:-1, -1] = translation
    return matrix


def _pose(row: NDArray[np.float64]) -> NDArray[np.float64]:
    return transform(Rotation.from_quat(row[ORIENTATION]).as_matrix(), row[POSITION])


@dataclass
class UsdcamRenderer:
    """usdcam color cameras for ``CameraRenderModule(renderer=partial(UsdcamRenderer, ...))``; depth fails at load (usdcam's depth probe leaves bodies where they rest)."""

    # A USD drawn in place of what the scene's root prim references (e.g. the scene's textured original), or None.
    environment: str | None = None
    # usdcam ``Look`` fields (shadows, samples, textures, near, sun_strength, ...); the rest keep usdcam's defaults.
    look: Mapping[str, Any] = field(default_factory=dict)
    # usdcam ``Style`` fields (MuJoCo's headlight, specular and which ``mjc:group``s are drawn); None: usdcam's.
    style: Mapping[str, Any] | None = None
    # Blender's AgX tables (an .npz); None: usdcam's built-in fit.
    agx_lut: str | None = None
    # Bake still geometry's lamp and sky light once (cached), so each frame draws only what moves lit live: usdcam's dimos:look:bake on the stage's RenderSettings.
    bake: bool = False
    # usdcam's cache cap ($USDCAM_CACHE_MAX_GB), GB; None: usdcam's. A bake is a few GB, and a cap under it bakes again on every start.
    cache_max_gb: float | None = None
    # The bake's lamps a texel keeps (dimos:look:bakeLampsPerTexel; None: usdcam's 4): 2 saves about 1 GB of RAM and of GPU memory for a barely visible change.
    bake_lamps_per_texel: int | None = None
    # The bake's light texels a metre (dimos:look:bakeTexelsPerMeter; None: usdcam's 10): 7 about halves its light pages, lamp shadows a little softer.
    bake_texels_per_meter: float | None = None
    # The body each camera rides is not drawn: a camera does not see its own housing (usdcam draws faces two-sided).
    hide_camera_bodies: bool = True
    # The worker binary; None: built from this checkout with ``build_command`` (or DIMOS_NATIVE_DIR's prebuilt).
    executable: str | None = None
    build_command: str = "cargo build --release --message-format=json -p dimos-sim2-usdcam"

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
        self._cancelled = threading.Event()

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        if self._process is not None:
            raise RuntimeError("close the existing camera scene before loading another")
        if not cameras or len({c.frame_id for c in cameras}) != len(cameras):
            raise ValueError("cameras require distinct, nonempty frame IDs")
        if any(not c.frame_id for c in cameras):
            raise ValueError("cameras require distinct, nonempty frame IDs")
        if any(c.depth for c in cameras):
            raise ValueError(
                "the usdcam renderer draws color cameras only; render depth with MujocoRenderer"
            )
        self._cancelled.clear()
        usd, bodies, mounts = self._stage(scene, cameras)
        self._bodies, self._mounts, self._revision = bodies, mounts, scene_revision(scene)
        hidden = (
            sorted({m.body for m in mounts if m.body is not None})
            if self.hide_camera_bodies
            else []
        )
        size = sum(c.width * c.height * RGB_BYTES for c in cameras)
        offsets = np.cumsum([0] + [c.width * c.height * RGB_BYTES for c in cameras])
        request = {
            "usd": str(usd),
            # usdcam finds a gprim's body by prim path; draws pose them in the same order as ``bodies``.
            "bodies": list(self._body_paths),
            "hidden": hidden,
            "cameras": [
                {
                    "width": c.width,
                    "height": c.height,
                    "fx": c.fx,
                    "fy": c.fy,
                    "cx": c.cx,
                    "cy": c.cy,
                    "offset": int(offset),
                    "size": c.width * c.height * RGB_BYTES,
                }
                for c, offset in zip(cameras, offsets, strict=False)
            ],
            "look": dict(self.look),
            "style": dict(self.style) if self.style is not None else None,
            "agx_lut": self.agx_lut,
            "cache_max_gb": self.cache_max_gb,
        }
        executable = self._executable()
        try:
            # An inherited descriptor needs no named shared memory and disappears with both processes.
            with tempfile.TemporaryFile() as pixels:
                pixels.truncate(size)
                self._memory = mmap.mmap(pixels.fileno(), size)
                for i, c in enumerate(cameras):
                    shape = (c.height, c.width, RGB_BYTES)
                    self._images[c.frame_id] = np.ndarray(
                        shape, np.uint8, self._memory, int(offsets[i])
                    )
                    self._cameras[c.frame_id] = i
                # Answers come on their own pipe: the worker's stdout is a library's prints, sent to stderr.
                answers, answers_out = os.pipe()
                self._answers = os.fdopen(answers, "rb")
                try:
                    self._process = subprocess.Popen(
                        [executable, str(pixels.fileno()), str(answers_out)],
                        pass_fds=(pixels.fileno(), answers_out),
                        stdin=subprocess.PIPE,
                        stdout=sys.stderr.fileno(),
                    )
                finally:
                    os.close(answers_out)
            logger.info("usdcam loaded the scene", usd=str(usd), **self._ask(request))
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
        poses = [_pose(row) for row in rows]
        views = []
        for name in camera_ids:
            # usdcam takes optical axes (+Z forward, +Y down); the prim is a USD camera (-Z forward, +Y up).
            optical = self._view(name, poses)
            optical[:3, :3] = optical[:3, :3] @ USD_FROM_OPTICAL
            views.append({"eye": optical[:3, 3].tolist(), "axes": optical[:3, :3].T.tolist()})
        request = {
            "cameras": [self._cameras[name] for name in camera_ids],
            "views": views,
            "bodies": [[row[POSITION].tolist(), row[ORIENTATION].tolist()] for row in rows],
        }
        self._ask(request)
        return {name: (self._images[name].copy(), _NO_DEPTH) for name in camera_ids}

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
        root = str(scene.asset_root) if scene.asset_root else ""
        layer = layer_from(pxr, resolve_usd_assets(scene.usd, root), "usdcam scene", root or None)
        stage = pxr.Usd.Stage.Open(layer)
        frames = world_frame_prims(stage)
        names = {path: name for name, path in frames.items()}
        # Bodies are named as MuJoCo names them (sim2.geometry.mujoco._bind_names), so a WorldState's IDs match.
        body_paths = [
            prim.GetPath() for prim in stage.Traverse() if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
        ]
        bodies = tuple(names.get(str(p)[1:], str(p)[1:]) for p in body_paths)
        self._body_paths = tuple(str(p) for p in body_paths)
        index = {str(p): i for i, p in enumerate(body_paths)}
        _hide_colliders(pxr, stage, body_paths)
        if self.bake:
            settings = [p for p in stage.Traverse() if p.GetTypeName() == "RenderSettings"]
            if not settings:
                raise ValueError("usdcam's bake is set on a RenderSettings, and the scene has none")
            looks = (
                ("dimos:look:bake", pxr.Sdf.ValueTypeNames.Bool, True),
                (
                    "dimos:look:bakeLampsPerTexel",
                    pxr.Sdf.ValueTypeNames.Int,
                    self.bake_lamps_per_texel,
                ),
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
        transforms = pxr.UsdGeom.XformCache()
        mounts = []
        for camera in cameras:
            path = frames.get(camera.usd_frame_id)
            prim = stage.GetPrimAtPath("/" + path) if path else None
            if not prim or not prim.IsA(pxr.UsdGeom.Camera):
                raise ValueError(
                    f"camera {camera.frame_id!r} draws from {camera.usd_frame_id!r}, which is not "
                    f"a USD Camera prim of the composed scene"
                )
            world = _matrix(transforms.GetLocalToWorldTransform(prim))
            carrier = prim
            while carrier and not carrier.IsPseudoRoot() and str(carrier.GetPath()) not in index:
                carrier = carrier.GetParent()
            if carrier and not carrier.IsPseudoRoot():
                rest = _matrix(transforms.GetLocalToWorldTransform(carrier))
                mounts.append(_Mount(index[str(carrier.GetPath())], np.linalg.inv(rest) @ world))
            else:
                mounts.append(_Mount(None, world))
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
            spec.referenceList.ClearEditsAndMakeExplicit()
            spec.referenceList.explicitItems = [pxr.Sdf.Reference(str(environment))]
        text = str(layer.ExportToString())
        # Named by content and written once, so usdcam's cache (keyed by each layer's size and time) stays valid.
        digest = hashlib.sha256(text.encode()).hexdigest()
        directory = Path(tempfile.gettempdir()) / "dimos_sim2_usdcam"
        directory.mkdir(exist_ok=True)
        usd = directory / f"scene_{digest}.usda"
        if not usd.exists():
            partial = usd.with_suffix(f".{os.getpid()}.tmp")
            partial.write_text(text)
            partial.replace(usd)
        return usd, bodies, mounts

    def _executable(self) -> str:
        if self.executable is not None:
            return self.executable
        native = prebuilt_native_dir()
        if native is not None:
            prebuilt = native / _WORKER / "bin" / _WORKER
            if not prebuilt.is_file():
                raise FileNotFoundError(f"no prebuilt {_WORKER} at {prebuilt}")
            return str(prebuilt)
        command = shlex.split(self.build_command)
        if not has_project_root() or shutil.which(command[0]) is None:
            raise FileNotFoundError(
                f"{_WORKER} is not built: give UsdcamRenderer(executable=...) or run it in a checkout with "
                f"{command[0]} ({self.build_command})"
            )
        built = subprocess.run(
            command, cwd=get_project_root(), stdout=subprocess.PIPE, check=True, text=True
        )
        for line in built.stdout.splitlines():
            message = json.loads(line) if line.startswith("{") else {}
            if (
                message.get("reason") == "compiler-artifact"
                and message["target"]["name"] == _WORKER
            ):
                if message.get("executable"):
                    return str(message["executable"])
        raise FileNotFoundError(f"{self.build_command!r} built no {_WORKER}")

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
        answer = json.loads(line)
        if not answer.get("ok"):
            raise RuntimeError(f"usdcam renderer: {answer.get('error')}")
        return dict(answer.get("loaded", {}))

    @property
    def pid(self) -> int | None:
        return self._process.pid if self._process is not None else None

    def cancel(self) -> None:
        self._cancelled.set()
        if self._process is not None and self._process.poll() is None:
            self._process.terminate()

    def close(self) -> None:
        process, self._process = self._process, None
        if process is not None:
            if process.stdin is not None:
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
