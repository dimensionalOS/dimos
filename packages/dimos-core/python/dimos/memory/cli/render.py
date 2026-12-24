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

"""Render any memory store into rerun.

Generic: walks the store's streams and logs every observation whose payload
implements ``to_rerun()`` (the :class:`RerunConvertible` convention). Streams
whose payload has no ``to_rerun`` are skipped. Each stream becomes an entity
path; observations share one ``time`` timeline relative to the requested start
or the first renderable arrivals. CameraInfo streams are the exception:
logged once as a Pinhole on their matching image entity (see
:func:`_pair_camera_infos`). Writes a ``.rrd`` and opens the viewer.
"""

from __future__ import annotations

from collections.abc import Generator
from contextlib import closing, contextmanager, nullcontext
from copy import copy
from decimal import Decimal
from functools import cache
from math import inf, isfinite, ulp
import os
from pathlib import Path
import sqlite3
import stat
import struct
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING, Any
from unicodedata import normalize

from dimos.core.packages import missing_package
from dimos.memory.backend import Backend
from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.observationstore.sqlite import SqliteObservationStore
from dimos.memory.store.mcap import McapStore
from dimos.memory.stream import Stream
from dimos.memory.utils.sqlite import conn_lock
from dimos.memory.utils.time_window import RecordingWindow, recording_start
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.helpers import needs_rerun
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.data import generated_sibling, writable_data_path
from dimos.utils.executable import find_executable, spawn_detached
from dimos.visualization.rerun.constants import mesh_chunk_path

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.memory.store.base import Store
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Transform import Transform


class RenderError(ValueError):
    """A requested export cannot be completed."""


def validate_render_times(seek: float | None, seconds: float | None) -> None:
    """Validate both entry points before resolving a dataset or creating an output."""
    if seconds is not None and (not isfinite(seconds) or seconds < 0):
        raise RenderError("--seconds must be finite and non-negative")
    if seek is not None:
        if not isfinite(seek) or seek < 0:
            raise RenderError("--seek must be finite and non-negative")
        if seconds == 0:
            raise RenderError("--seconds must be positive with --seek")


def _clip_store(store: Store) -> Store:
    """Use metadata for the clock even if an eager SQLite join would lose a missing image."""
    if isinstance(store, McapStore):
        raise RenderError("--seek requires a SQLite recording (.db)")
    view = copy(store)
    view._streams = dict(store.streams.items())
    for name, stream in view._streams.items():
        source = stream._source
        if isinstance(source, Backend) and source.eager_blobs:
            # Keep changes local to this export. The caller may still need eager reads.
            backend = copy(source)
            backend.eager_blobs = False
            if isinstance(source.metadata_store, SqliteObservationStore):
                metadata = copy(source.metadata_store)
                metadata._blob_store_conn_match = False
                backend.metadata_store = metadata
            view._streams[name] = Stream(backend)
    return view


def _clip_window(store: Store, seek: float, seconds: float | None) -> RecordingWindow:
    first = recording_start(store)
    if first is None:
        raise RenderError("Cannot seek in an empty recording")
    # Round each boundary only once so adjacent decimal cuts meet. At epoch
    # scale the stored float already spans multiple nanoseconds, keep it exact.
    origin = Decimal.from_float(first) if ulp(first) > 1e-9 else Decimal(str(first))
    offset = origin + Decimal(str(seek))
    start = float(offset)
    end = inf if seconds is None else float(offset + Decimal(str(seconds)))
    if not isfinite(start) or (seconds is not None and (not isfinite(end) or end <= start)):
        raise RenderError("Requested time window is out of range")
    return RecordingWindow(start, end)


_COLLISION = "--out must differ from the source recording and its payloads"


def _check_missing(path: Path, target: Path) -> None:
    """A dangling payload may point through another name for the output directory."""
    destination = path.resolve()
    # On macOS an absent name may have aliases differing in case or Unicode form.
    if normalize("NFC", destination.name.casefold()) != normalize("NFC", target.name.casefold()):
        return
    try:
        if destination.parent.samefile(target.parent):
            raise RenderError(_COLLISION)
    except FileNotFoundError:
        # The output directory exists, but this payload's parent does not.
        return


def _check_payloads(folder: Path, target: Path, existing: os.stat_result | None) -> None:
    """Protect file-backed streams, including links out of the payload directory."""
    try:
        folder.stat()
    except FileNotFoundError:
        _check_missing(folder, target)
        return
    if target.name.lower().endswith(".bin") and folder.samefile(target.parent):
        raise RenderError(_COLLISION)
    # Check links even when the output does not exist yet.
    with os.scandir(folder) as entries:
        for entry in entries:
            if not entry.name.lower().endswith(".bin") or not entry.name[:-4].isdigit():
                continue
            if entry.is_symlink() or (existing is not None and existing.st_nlink > 1):
                try:
                    payload = entry.stat()
                except FileNotFoundError:
                    _check_missing(Path(entry.path), target)
                    continue
                if existing is not None and os.path.samestat(existing, payload):
                    raise RenderError(_COLLISION)


def _export_target(store: Store, out: str) -> Path:
    """Check the actual directory entry, including aliases of separately stored payloads."""
    parent, leaf = os.path.split(out)
    if leaf in ("", ".", ".."):
        raise RenderError(f"Output must be a file, not a directory: {out}")
    # Let the OS reject invalid traversals before normalizing a path like link/../clip.
    parent_stat = os.stat(parent or ".")
    target = writable_data_path(Path(parent or ".").resolve(strict=True) / leaf)
    if not stat.S_ISDIR(parent_stat.st_mode) or not os.path.samestat(
        parent_stat, target.parent.stat()
    ):
        raise RenderError(f"Invalid output directory: {parent}")
    try:
        existing = os.lstat(out)
    except FileNotFoundError:
        existing = None
    if existing is not None:
        if stat.S_ISLNK(existing.st_mode):
            raise RenderError(f"{_COLLISION}. Choose a regular file instead of a symlink")
        if not stat.S_ISREG(existing.st_mode):
            raise RenderError(f"Output must be a regular file, not a directory or device: {out}")

    owners: list[Any] = [store]
    for name, stream in store.streams.items():
        backend = stream._source
        if not isinstance(backend, Backend):
            continue
        blobs = backend.blob_store
        owners.extend((backend.metadata_store, blobs, backend.vector_store))
        if isinstance(blobs, FileBlobStore):
            _check_payloads(blobs._path(name, 0).parent, target, existing)

    # SQLite's live connections know the real paths even for external stores
    # and relative names opened before a change of working directory.
    databases: set[str] = set()
    connections = {getattr(owner, "_conn", None) for owner in owners}
    connections.add(getattr(store, "_registry_conn", None))
    for conn in connections:
        if isinstance(conn, sqlite3.Connection):
            with conn_lock(conn):
                databases.update(
                    path for _, _, path in conn.execute("PRAGMA database_list") if path
                )
    if isinstance(store, McapStore):
        databases.add(store.config.path)
    for path in databases:
        for suffix in ("", "-wal", "-shm", "-journal"):
            source = Path(path + suffix)
            try:
                identity = source.stat()
            except FileNotFoundError:
                if not suffix:
                    raise
                _check_missing(source, target)
                continue
            if existing is not None and os.path.samestat(existing, identity):
                raise RenderError(_COLLISION)
    return target


@contextmanager
def _rrd_export(target: Path) -> Iterator[None]:
    """Replace an existing clip only after the writer closes and its manifest can be read."""
    import rerun as rr
    from rerun.experimental import RrdReader

    from dimos.visualization.rerun.init import rerun_init

    with TemporaryDirectory(dir=target.parent, prefix=".rerun-") as scratch:
        staged = Path(scratch) / "clip.rrd"
        # Keep replacements private even if the writer normally creates shared files.
        if target.exists():
            staged.touch(mode=0o600, exist_ok=False)
        rerun_init("dimos mem rerun")
        try:
            if not rr.is_enabled():
                raise RenderError("Rerun recording is disabled")
            rr.save(str(staged))
            yield
        finally:
            rr.rerun_shutdown()
        try:
            RrdReader(staged).store()
        except (OSError, RuntimeError, ValueError) as exc:
            raise RenderError(f"Rerun did not finish writing {target}") from exc
        try:
            previous = target.lstat()
        except FileNotFoundError:
            pass
        else:
            if not stat.S_ISREG(previous.st_mode) or previous.st_uid != staged.stat().st_uid:
                raise RenderError(
                    f"Cannot replace {target}: expected a regular file with the same owner"
                )
            # A rename can change the group. Never transfer group or other access.
            staged.chmod(previous.st_mode & 0o600)
        staged.replace(target)


def _render_rows(
    source: Stream[Any],
    selected: Stream[Any],
    window: RecordingWindow | None,
    *,
    preview: bool = False,
) -> Iterator[tuple[Observation[Any], Any]]:
    """Convert clip media once per pass, skipping bad packets before preview or logging."""
    if preview and window and source.data_type is CameraInfo:
        for observation in _camera_rows(selected, window.start):
            yield observation, None
        return
    if window is None or source.data_type not in (
        Image,
        CompressedImage,
        CompressedVideo,
        CameraInfo,
    ):
        for observation in selected.limit(1) if preview else selected:
            yield observation, None
        return
    yield from _clip_packets(selected)


def _clip_packets(
    stream: Stream[Any], *, first_info: Observation[CameraInfo] | None = None
) -> Iterator[tuple[Observation[Any], Any]]:
    """Read clip packets lazily. Calibration searches only need the decoded message."""
    calibration = first_info is not None or stream.data_type is CameraInfo
    rows = iter(stream)
    # A decode traceback can outlive the store. Release the cursor before it closes.
    with closing(rows) if isinstance(rows, Generator) else nullcontext():
        for obs in rows:
            if first_info is not None and obs.id == first_info.id:
                yield first_info, None
                continue
            try:
                payload = obs.data
                if payload is None or (calibration and not isinstance(payload, CameraInfo)):
                    continue
                if isinstance(payload, Image) and not payload:
                    raise ValueError("empty image")
                if isinstance(payload, CompressedImage):
                    if not payload.data:
                        raise ValueError("empty image")
                    payload.decode()
                converted = None if calibration else payload.to_rerun()
            except KeyError as error:
                # SqliteBlobStore wraps failed queries in KeyError. Only a missing
                # file is recoverable when a storage exception is chained.
                cause = error.__cause__ or error.__context__
                if cause is not None and not isinstance(cause, FileNotFoundError):
                    raise
                # A missing blob and a codec KeyError both disqualify calibration.
                # For media, keep requiring confirmation that the blob is absent.
                if not calibration:
                    backend = stream._source
                    if not isinstance(backend, Backend) or backend.blob_store is None:
                        raise
                    try:
                        backend.blob_store.get(backend.name, obs.id)
                    except KeyError as exc:
                        if isinstance(exc.__context__, sqlite3.Error):
                            raise
                    else:
                        raise
                print(f"  skip packet at {obs.ts}: {error}")
                continue
            except (ValueError, struct.error, EOFError) as exc:
                print(f"  skip packet at {obs.ts}: {exc}")
                continue
            yield obs, converted


def _tf_edges(obs: Observation[TFMessage]) -> Iterator[tuple[float, Transform]]:
    """A transform becomes available at the later of its stamp and its observation."""
    if obs.data and isfinite(obs.ts):
        for transform in obs.data.transforms:
            if isfinite(transform.ts):
                yield max(obs.ts, transform.ts), transform


def _observed_tf(rows: Iterator[Observation[TFMessage]]) -> Iterator[Observation[TFMessage]]:
    with closing(rows) if isinstance(rows, Generator) else nullcontext():
        for obs in rows:
            by_time: dict[float, list[Transform]] = {}
            for ts, transform in _tf_edges(obs):
                by_time.setdefault(ts, []).append(transform)
            for ts, transforms in by_time.items():
                yield obs.derive(data=TFMessage(*transforms), ts=ts)


def _clip_tf(
    stream: Stream[TFMessage],
    window: RecordingWindow,
    latest: dict[str, Transform],
) -> tuple[Stream[TFMessage], bool]:
    """Retain one prior pose per child. A bundle may straddle either boundary."""
    first_row = window.start
    saw_edge = False
    for obs in stream.time_range(-inf, window.start):
        for ts, transform in _tf_edges(obs):
            saw_edge = True
            if window.start <= ts < window.end:
                first_row = min(first_row, obs.ts)
            child = transform.child_frame_id
            # Availability gates the cut. Rank by pose stamp, last arrival wins ties.
            if ts <= window.start and (child not in latest or transform.ts >= latest[child].ts):
                latest[child] = transform
    rows = RecordingWindow(first_row, window.end).apply(stream)
    return window.apply(rows.transform(_observed_tf)), saw_edge


def _camera_rows(
    stream: Stream[CameraInfo], start: float, first: Observation[CameraInfo] | None = None
) -> Iterator[Observation[CameraInfo]]:
    """Search the end-bounded stream backwards from the cut, then forwards."""
    previous = stream.time_range(-inf, start).order_by("ts", desc=True)
    for candidates in (previous, stream.after(start).order_by("ts")):
        for observation, _ in _clip_packets(candidates, first_info=first):
            yield observation


def _pair_camera_infos(
    renderable: list[tuple[str, Stream[Any], Observation[Any]]],
    *,
    seek_start: float | None = None,
) -> tuple[dict[str, tuple[CameraInfo, str]], set[str]]:
    """Match each CameraInfo stream to the Image stream(s) it calibrates.

    Without seek, only raw images participate in pairing and the lone-pair
    fallback. Clips require the same frame and dimensions for either format.
    Returns (image stream -> (CameraInfo, parent frame), paired stream names).
    """
    infos = [
        (name, stream, first)
        for name, stream, first in renderable
        if isinstance(first.data, CameraInfo)
    ]
    images = [
        (name, first.data)
        for name, _, first in renderable
        if isinstance(first.data, Image)
        or (seek_start is not None and isinstance(first.data, CompressedImage))
    ]

    pinholes: dict[str, tuple[CameraInfo, str]] = {}
    paired: set[str] = set()
    if not infos or not images:
        return pinholes, paired
    if seek_start is not None:
        # A resized preview can retain its source frame ID. Decode its size once,
        # independent of the number of calibration rows or streams.
        cameras: dict[tuple[str, int, int], list[str]] = {}
        for name, image in images:
            if image.frame_id:
                pixels = image.decode() if isinstance(image, CompressedImage) else image
                cameras.setdefault((image.frame_id, pixels.width, pixels.height), []).append(name)
        if not cameras:
            return pinholes, paired
        for info_name, stream, first in infos:
            remaining = cameras.copy()
            # The stream already excludes the end. Stop as soon as each camera
            # has its latest compatible prior row or its first later one.
            for observation in _camera_rows(stream, seek_start, first):
                info = observation.data
                matches = remaining.pop((info.frame_id, info.width, info.height), None)
                if not matches:
                    continue
                paired.add(info_name)
                for target in matches:
                    if target in pinholes:
                        current = pinholes[target][0].ts
                        if observation.ts < current <= seek_start or (
                            observation.ts > seek_start and observation.ts > current
                        ):
                            continue
                    pinholes[target] = (info.with_ts(observation.ts), info.frame_id)
                if not remaining:
                    break
        return pinholes, paired

    for info_name, _, first in infos:
        info = first.data
        targets = [
            (name, image)
            for name, image in images
            if image.frame_id and image.frame_id == info.frame_id
        ]
        if not targets and len(infos) == 1 and len(images) == 1:
            targets = [images[0]]
            print(
                f"  {info_name}: frame_id {info.frame_id!r} matches no image stream, "
                f"pairing with {targets[0][0]!r} as the only image stream"
            )
        if not targets:
            print(f"  {info_name}: no compatible image stream for frame_id {info.frame_id!r}")
            continue
        for target, image in targets:
            pinholes[target] = (info, image.frame_id or info.frame_id)
        paired.add(info_name)
    return pinholes, paired


def _frame_first_seen(
    renderable: list[tuple[str, Stream[Any], Observation[Any]]],
    frames: set[str],
    *,
    seeking: bool = False,
) -> dict[str, float]:
    """ts of the first tf observation that defines each frame in ``frames``.

    A Pinhole parented to a tf frame resolves at the origin until that frame
    exists, so it must be logged when its own frame first appears, not at the
    first tf message overall (which may be an unrelated or static edge).
    A clip can include earlier transforms arriving later in the stream.
    """
    seen: dict[str, float] = {}
    for _, stream, first in renderable:
        if not frames or not isinstance(first.data, TFMessage):
            continue
        missing = set(frames)
        for obs in stream:
            if not missing:
                break
            if obs.data is None:
                continue
            for t in obs.data.transforms:
                if t.child_frame_id in missing:
                    if not seeking:
                        missing.discard(t.child_frame_id)
                    seen[t.child_frame_id] = min(obs.ts, seen.get(t.child_frame_id, obs.ts))
    return seen


def _mesh_colours() -> Any:
    """The bridge's mesh theme, or None when dimos-mapping is missing. Core runs without it."""
    try:
        from dimos.mapping.experimental.mesh import MeshColours
    except ModuleNotFoundError as error:
        package = missing_package(error)
        if package is None:
            raise
        print(f"  meshes keep their default colour: colours by height need {package}")
        return None
    return MeshColours()


def _open_viewer(rrd: str) -> None:
    exe = find_executable("rerun")
    if exe:
        spawn_detached([exe, rrd])
        print(f"  opening {rrd} in rerun")
    else:
        print(f"  rerun viewer not found; open manually:\n    rerun {rrd}")


@needs_rerun
def render_store(
    store: Store,
    *,
    out: str | None = None,
    seek: float | None = None,
    seconds: float | None = None,
    no_gui: bool = False,
    root: str | None = None,
) -> str:
    """Render ``store`` to a ``.rrd`` and (unless ``no_gui``) open the rerun viewer.

    Explicit ``seek`` uses a half-open interval from the recording start.
    Otherwise ``seconds`` includes the endpoint from the first renderable
    arrivals. ``root`` nests every stream under that entity path
    (``<root>/<name>``) — except a stream whose name matches ``root``'s last
    segment, which stays at ``<root>`` itself. Returns the ``.rrd`` path.
    """
    # Load the optional Rerun SDK only when rendering.
    import rerun as rr

    from dimos.core.introspection.utils import GROUP_COLORS
    from dimos.memory.utils.progress import progress
    from dimos.msgs.nav_msgs.Path import Path as NavPath
    from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh
    from dimos.msgs.tf2_msgs.TFMessage import TfFrameTree

    validate_render_times(seek, seconds)
    window = None
    if seek is not None:
        store = _clip_store(store)
        window = _clip_window(store, seek, seconds)
    if out is None:
        src = getattr(store.config, "path", None) or "store"
        out = str(generated_sibling(Path(src).with_suffix(".rrd")))
    else:
        writable_data_path(out)
    target = _export_target(store, out)

    base = root.strip("/") if root else ""

    def entity(name: str) -> str:
        # <root>/<name>, but a stream named like root's last segment stays at <root>.
        if not base:
            return name
        return base if name == base.rsplit("/", 1)[-1] else f"{base}/{name}"

    # Discover renderable streams (payload has a working to_rerun) + shared anchor.
    renderable: list[tuple[str, Stream[Any], Observation[Any]]] = []
    latest: dict[str, Transform] = {}
    has_tf = False
    unchecked_tf: list[Stream[TFMessage]] = []
    for name, stream in store.streams.items():
        selected = stream
        if window and stream.data_type is TFMessage:
            selected, saw_edge = _clip_tf(stream, window, latest)
            has_tf |= saw_edge
            if not saw_edge:
                unchecked_tf.append(stream)
        elif window:
            selected = window.apply(stream)
            if stream.data_type is CameraInfo:
                # Retain history only for pairing. Unpaired streams are cut below.
                selected = stream.before(window.end)
            elif stream.data_type in (Image, CompressedImage):
                # Pin the image to its earliest valid frame. Video keeps packet order.
                selected = selected.order_by("ts")
            elif stream.data_type is not object and not hasattr(stream.data_type, "to_rerun"):
                continue
        first, preview = next(_render_rows(stream, selected, window, preview=True), (None, None))
        if first is None:
            continue
        data = first.data
        if not hasattr(data, "to_rerun"):
            print(f"  skip {name}: {type(data).__name__} has no to_rerun()")
            continue
        try:
            if preview is None:
                preview = data.to_rerun()
        except Exception as error:
            if window is not None:
                raise
            print(f"  skip {name}: to_rerun() failed ({error})")
            continue
        if (
            window
            and seek
            and isinstance(preview, rr.VideoStream)
            and stream.before(window.start).exists()
        ):
            print(
                f"  {name}: video may start at the next keyframe. Reduce --seek to include earlier packets."
            )
        if isinstance(data, TFMessage):
            # An empty first arrival still anchors a full export.
            has_tf |= bool(data)
            if window is None and not data:
                unchecked_tf.append(stream)
        renderable.append((name, selected, first))

    # Paired camera_info streams are logged once below; keep their stale ts out of t0.
    pinholes, paired = _pair_camera_infos(renderable, seek_start=window.start if window else None)
    unpaired = []
    for name, selected, first in renderable:
        if name in paired:
            continue
        if window and selected.data_type is CameraInfo:
            selected = window.apply(selected).order_by("ts")
            if not selected.exists():
                continue
        unpaired.append((name, selected, first))
    renderable = unpaired

    if not renderable:
        if window:
            raise RenderError("No renderable observations in the requested window")
        print("nothing renderable in this store")
        return out
    t0 = window.start if window else min(first.ts for _, _, first in renderable)

    # Log each pinhole when its own parent frame first appears in tf: before
    # that the frame is undefined and the pinhole would sit at the origin.
    # Static only when the store has no tf at all.
    if not window and pinholes and not has_tf:
        has_tf = any(obs.data for stream in unchecked_tf for obs in stream)
    if window and pinholes and not has_tf and isfinite(window.end):
        # _clip_tf checked arrivals through the start. A later arrival inside
        # the clip can still carry a transform stamped at or beyond the end.
        has_tf = any(
            True
            for stream in unchecked_tf
            for obs in stream.after(window.start)
            for _ in _tf_edges(obs)
        )
    frames = {frame for _, frame in pinholes.values()}
    frame_at = _frame_first_seen(renderable, frames - latest.keys(), seeking=window is not None)

    with _rrd_export(target):
        for image_name, (info, frame) in pinholes.items():
            pinhole = info.to_rerun_pinhole(optical_frame=frame)
            at = t0 if not has_tf or frame in latest else frame_at.get(frame)
            if not has_tf and (window is None or info.ts <= t0):
                rr.log(entity(image_name), pinhole, static=True)
                print(f"  {image_name}: pinhole from camera_info (frame {frame!r}, static: no tf)")
            elif at is None:
                print(f"  {image_name}: pinhole skipped, frame {frame!r} never appears in tf")
            elif window is None and seconds is not None and at - t0 > seconds:
                print(
                    f"  {image_name}: pinhole skipped, frame {frame!r} first appears after the window"
                )
            else:
                if window:
                    at = max(at, info.ts)
                rr.set_time("time", duration=at - t0)
                rr.log(entity(image_name), pinhole)
                print(
                    f"  {image_name}: pinhole from camera_info (frame {frame!r} at +{at - t0:.2f}s)"
                )

        tf_tree = TfFrameTree()
        # Emit one winning pose per child, including updates exactly at the cut.
        logged_pose = False
        if latest:
            rr.set_time("time", duration=0.0)
            for tf_path, arch in TFMessage(*latest.values()).to_rerun(tf_tree):
                rr.log(tf_path, arch)
                logged_pose = True
        # Carried state alone cannot make an empty window drawable.
        emitted = False
        # MeshColours tracks heights across chunks in this recording.
        get_mesh_colours = cache(_mesh_colours)
        path_colours: dict[str, tuple[int, int, int]] = {}
        for name, stream, _ in renderable:
            path = entity(name)
            attached: str | None = None
            # Stored streams iterate in arrival order, not timestamp order: let the store select
            # every observation up to the cutoff instead of stopping at the first one past it.
            if window is None and seconds is not None:
                stream = stream.time_range(-inf, t0 + seconds)
            # Count selected rows before transforms so progress needs no extra image decodes.
            source: Stream[Any] = store.stream(name)
            total = window.apply(source).count() if window else source.count()
            with progress(total, label=name) as report:
                for obs, converted in _render_rows(source, stream, window):
                    if obs.data is None:  # e.g. a truncated/corrupt frame that failed to decode
                        report(obs)
                        continue
                    rr.set_time("time", duration=obs.ts - t0)
                    if isinstance(obs.data, TFMessage):  # absolute tf paths, like the bridge
                        if window and source.data_type is TFMessage and obs.ts == t0:
                            emitted |= logged_pose
                            report(obs)
                            continue  # already ranked and logged above
                        for tf_path, arch in obs.data.to_rerun(tf_tree):
                            rr.log(tf_path, arch)
                            emitted = True
                        report(obs)
                        continue
                    if isinstance(obs.data, TriangleMesh):
                        mesh_colours = get_mesh_colours()
                        if mesh_colours is not None:  # the bridge's mesh theme
                            for entry in mesh_colours(obs.data):
                                rr.log(entry.path, entry.archetype, static=entry.static)
                                emitted = True
                        else:  # an entity per chunk, or each chunk would replace the one before
                            rr.log(mesh_chunk_path(obs.data.key), obs.data.to_rerun(), static=True)
                            emitted = True
                        report(obs)
                        continue
                    if converted is not None:
                        data = converted
                    elif isinstance(
                        obs.data, NavPath
                    ):  # thin, at true height, one colour per stream
                        # The blueprint graph palette, assigned in stream order so paths stay distinct.
                        hex_colour = GROUP_COLORS[len(path_colours) % len(GROUP_COLORS)]
                        colour = path_colours.setdefault(
                            name,
                            (
                                int(hex_colour[1:3], 16),
                                int(hex_colour[3:5], 16),
                                int(hex_colour[5:7], 16),
                            ),
                        )
                        data = obs.data.to_rerun(color=colour, z_offset=0.0, radii=0.015)
                    else:
                        data = obs.data.to_rerun()
                    if data is None or (isinstance(data, list) and not data):
                        report(obs)
                        continue
                    if isinstance(data, list):  # RerunMulti: [(subpath, archetype), ...]
                        for sub, arch in data:
                            rr.log(f"{path}/{sub}", arch)
                    else:
                        rr.log(path, data)
                    emitted = True
                    # Pin the entity to its message frame so tf places it, as the bridge does.
                    frame_id = getattr(obs.data, "frame_id", None)
                    if frame_id and frame_id != attached and not isinstance(data, rr.Transform3D):
                        rr.log(path, rr.Transform3D(parent_frame=f"tf#/{frame_id}"))
                        attached = frame_id
                    report(obs)

        if not emitted:
            raise RenderError("No renderable observations in the requested window")

    print(f"wrote {out}")
    if not no_gui:
        _open_viewer(out)
    return out
