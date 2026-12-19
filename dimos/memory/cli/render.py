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

from decimal import Decimal
from math import inf, isfinite
from pathlib import Path
from typing import TYPE_CHECKING, Any

from dimos.memory.utils.time_window import RecordingWindow, recording_start
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TfFrameTree, TFMessage
from dimos.utils.data import generated_sibling, writable_data_path
from dimos.utils.executable import find_executable, spawn_detached

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Transform import Transform


class RenderError(ValueError):
    """A requested export cannot be started."""


def _seek_window(store: Store, seek: float | None, seconds: float | None) -> RecordingWindow | None:
    if seconds is not None and (not isfinite(seconds) or seconds < 0):
        raise RenderError("--seconds must be finite and non-negative")
    if seek is None:
        return None
    if seconds == 0:
        raise RenderError("--seconds must be positive with --seek")
    if not isfinite(seek) or seek < 0:
        raise RenderError("--seek must be finite and non-negative")
    # Even --seek 0 without a duration needs a finite display origin.
    first = recording_start(store)
    if first is None:
        raise RenderError("Cannot seek in an empty recording")
    start = first + seek
    # Sum decimal offsets so 0.4 + 0.2 reaches the same boundary as a separate --seek 0.6.
    end = inf if seconds is None else first + float(Decimal(str(seek)) + Decimal(str(seconds)))
    if not isfinite(start) or (seconds is not None and (not isfinite(end) or end <= start)):
        raise RenderError("Requested time window is out of range")
    return RecordingWindow(start, end)


def _tf_edges(obs: Observation[TFMessage]) -> Iterator[tuple[float, Transform]]:
    """Each edge becomes available at the later of its stamp and the row time."""
    if not isfinite(obs.ts) or not obs.data:
        return
    for transform in obs.data.transforms:
        if isfinite(transform.ts):
            yield max(obs.ts, transform.ts), transform


def _observed_tf(rows: Iterator[Observation[TFMessage]]) -> Iterator[Observation[TFMessage]]:
    """Split only bundles whose edges need different log times or filtering."""
    for obs in rows:
        by_time: dict[float, list[Transform]] = {}
        for ts, transform in _tf_edges(obs):
            by_time.setdefault(ts, []).append(transform)
        for ts, transforms in by_time.items():
            if ts == obs.ts and len(transforms) == len(obs.data):
                yield obs
            else:
                yield obs.derive(data=TFMessage(*transforms), ts=ts)


def _seek_tf(
    stream: Stream[TFMessage],
    window: RecordingWindow,
    latest: dict[str, tuple[float, Transform]],
) -> Stream[TFMessage]:
    """Collect prior state and widen the row query only for bundles crossing the cut."""
    first_row = window.start
    for obs in stream.time_range(-inf, window.start):
        for ts, transform in _tf_edges(obs):
            if window.start <= ts < window.end:
                first_row = min(first_row, obs.ts)
            child = transform.child_frame_id
            if ts <= window.start and (child not in latest or ts >= latest[child][0]):
                latest[child] = (ts, transform)

    rows = RecordingWindow(first_row, window.end).apply(stream)
    return window.apply(rows.transform(_observed_tf))


def _pair_camera_infos(
    renderable: list[tuple[str, Stream[Any], Observation[Any]]],
    *,
    seek_start: float | None = None,
) -> tuple[dict[str, tuple[CameraInfo, str]], set[str]]:
    """Match each CameraInfo stream to the Image stream(s) it calibrates.

    Pair by ``frame_id``. Without a seek, a lone calibration and image stream
    also pair if their frames differ, using the image's frame as the parent.
    Returns (image stream -> (CameraInfo, parent frame), paired stream names).
    """
    infos = [(n, f) for n, _, f in renderable if isinstance(f.data, CameraInfo)]
    images = [(n, f.data) for n, _, f in renderable if isinstance(f.data, Image)]

    pinholes: dict[str, tuple[CameraInfo, str]] = {}
    paired: set[str] = set()
    for info_name, obs in infos:
        # Schedule calibration on the observation clock, even if the header differs.
        info = obs.data.with_ts(obs.ts) if seek_start is not None else obs.data
        targets = [(n, img) for n, img in images if img.frame_id and img.frame_id == info.frame_id]
        # A seek can exclude other cameras. A lone remaining image may be unrelated.
        if seek_start is None and not targets and len(infos) == 1 and len(images) == 1:
            targets = [images[0]]
            print(
                f"  {info_name}: frame_id {info.frame_id!r} matches no image stream, "
                f"pairing with {targets[0][0]!r} as the only image stream"
            )
        if not targets:
            print(f"  {info_name}: no image stream matches frame_id {info.frame_id!r}")
            continue
        for target, img in targets:
            if seek_start is not None and target in pinholes:
                # Aligned cameras can share a frame. Keep the latest calibration
                # known at the start, or the earliest in the window if none was known.
                current = pinholes[target][0].ts
                if info.ts < current <= seek_start:
                    continue
                if info.ts > seek_start and info.ts > current:
                    continue
            pinholes[target] = (info, img.frame_id or info.frame_id)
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
    A seek must also consider earlier timestamps arriving later in the window.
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


def _open_viewer(rrd: str) -> None:
    exe = find_executable("rerun")
    if exe:
        spawn_detached([exe, rrd])
        print(f"  opening {rrd} in rerun")
    else:
        print(f"  rerun viewer not found; open manually:\n    rerun {rrd}")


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

    Explicit ``seek`` uses a half-open window from the recording start.
    Otherwise ``seconds`` keeps the inclusive cutoff from the first renderable
    arrivals. ``root`` nests every stream under that entity path
    (``<root>/<name>``) — except a stream whose name matches ``root``'s last
    segment, which stays at ``<root>`` itself. Returns the ``.rrd`` path.
    """
    import rerun as rr

    from dimos.core.introspection.utils import GROUP_COLORS
    from dimos.memory.utils.progress import progress
    from dimos.msgs.nav_msgs.Path import Path as NavPath
    from dimos.msgs.shape_msgs.TriangleMesh import TriangleMesh
    from dimos.visualization.rerun.init import rerun_init

    window = _seek_window(store, seek, seconds)
    src = getattr(store.config, "path", None)
    if out is None:
        out = str(generated_sibling(Path(src or "store").with_suffix(".rrd")))
    else:
        writable_data_path(out)
    if src and Path(out).exists() and Path(out).samefile(src):
        raise RenderError("--out must differ from the source recording")

    base = root.strip("/") if root else ""

    def entity(name: str) -> str:
        # <root>/<name>, but a stream named like root's last segment stays at <root>.
        if not base:
            return name
        return base if name == base.rsplit("/", 1)[-1] else f"{base}/{name}"

    # Discover renderable streams (payload has a working to_rerun) + shared anchor.
    renderable: list[tuple[str, Stream[Any], Observation[Any]]] = []
    latest_tf: dict[str, tuple[float, Transform]] = {}
    has_tf = False
    for name, stream in store.streams.items():
        if window and stream.data_type is TFMessage:
            selected = _seek_tf(stream, window, latest_tf)
        else:
            selected = window.apply(stream) if window else stream
        try:
            if window and stream.data_type is CameraInfo:
                try:
                    first = stream.time_range(-inf, window.start).last()
                except LookupError:
                    first = selected.order_by("ts").first()
            else:
                first = selected.first()
        except LookupError:
            # A missing frame differs from a recording with no TF at all.
            if window and stream.data_type is TFMessage and stream.exists():
                has_tf = True
            continue
        data = first.data
        if not hasattr(data, "to_rerun"):
            print(f"  skip {name}: {type(data).__name__} has no to_rerun()")
            continue
        try:
            is_video = isinstance(data.to_rerun(), rr.VideoStream)
        except Exception as e:
            print(f"  skip {name}: to_rerun() failed ({e})")
            continue
        if window and seek and is_video and stream.before(window.start).exists():
            print(
                f"  [warning] {name} video may not decode until the next keyframe. "
                "A short window may show no frames. Reduce --seek to include an earlier "
                "keyframe and increase --seconds by the same amount if set."
            )
        if isinstance(data, TFMessage):
            has_tf = True
        renderable.append((name, selected, first))

    # A prior calibration is only a pairing candidate. If unpaired, keep the
    # stream whenever it has actual rows to render in the selected window.
    pinholes, paired = _pair_camera_infos(renderable, seek_start=window.start if window else None)
    renderable = [
        (name, selected, first)
        for name, selected, first in renderable
        if name not in paired and (window is None or first.ts >= window.start or selected.exists())
    ]

    if not renderable:
        if window is not None:
            raise RenderError("No renderable observations in the requested window")
        print("nothing renderable in this store")
        return out
    t0 = window.start if window else min(first.ts for _, _, first in renderable)

    # Log each pinhole when its own parent frame first appears in tf: before
    # that the frame is undefined and the pinhole would sit at the origin.
    # Static only when the store has no tf at all.
    # A real update at zero supersedes the prior pose for that child.
    prior = TFMessage(*(transform for ts, transform in latest_tf.values() if ts < t0))
    frame_at = {t.child_frame_id: t0 for t in prior.transforms}
    frames = {frame for _, frame in pinholes.values()}
    frame_at.update(_frame_first_seen(renderable, frames - frame_at.keys(), seeking=bool(window)))

    rerun_init("dimos mem rerun")
    rr.save(out)

    tf_tree = TfFrameTree()
    if prior.transforms:
        print(f"  using last known tf at window start for {len(prior)} frames")
        rr.set_time("time", duration=0.0)
        for tf_path, arch in prior.to_rerun(tf_tree):
            rr.log(tf_path, arch)
    if window:
        if not has_tf:
            print("  no tf in recording")
        for name, _, first in renderable:
            if isinstance(first.data, Image) and name not in pinholes:
                print(f"  {name}: no matching camera_info before the window ends")

    for image_name, (info, frame) in pinholes.items():
        pinhole = info.to_rerun_pinhole(optical_frame=frame)
        at = frame_at.get(frame) if has_tf else t0
        if not has_tf and window is None:
            rr.log(entity(image_name), pinhole, static=True)
            print(f"  {image_name}: pinhole from camera_info (frame {frame!r}, static: no tf)")
        elif at is None:
            print(f"  {image_name}: pinhole skipped, frame {frame!r} never appears in tf in range")
        elif window is None and seconds is not None and at - t0 > seconds:
            print(
                f"  {image_name}: pinhole skipped, frame {frame!r} first appears after the window"
            )
        else:
            if window:
                at = max(at, info.ts)
            rr.set_time("time", duration=at - t0)
            rr.log(entity(image_name), pinhole)
            print(f"  {image_name}: pinhole from camera_info (frame {frame!r} at +{at - t0:.2f}s)")

    mesh_colours: Any = None
    path_colours: dict[str, tuple[int, int, int]] = {}
    for name, stream, _ in renderable:
        path = entity(name)
        attached: str | None = None
        # Stored streams iterate in arrival order, not timestamp order: let the store select
        # every observation up to the cutoff instead of stopping at the first one past it.
        if window is None and seconds is not None:
            stream = stream.time_range(-inf, t0 + seconds)
        with progress(store.stream(name).count(), label=name) as report:
            for obs in stream:
                if obs.data is None:  # e.g. a truncated/corrupt frame that failed to decode
                    report(obs)
                    continue
                rr.set_time("time", duration=obs.ts - t0)
                if isinstance(obs.data, TFMessage):  # absolute tf paths, like the bridge
                    for tf_path, arch in obs.data.to_rerun(tf_tree):
                        rr.log(tf_path, arch)
                    report(obs)
                    continue
                if isinstance(obs.data, TriangleMesh):  # the bridge's mesh theme
                    if mesh_colours is None:
                        from dimos.mapping.experimental.mesh import MeshColours

                        mesh_colours = MeshColours()
                    for entry in mesh_colours(obs.data):
                        rr.log(entry.path, entry.archetype, static=entry.static)
                    report(obs)
                    continue
                if isinstance(obs.data, NavPath):  # thin, at true height, one colour per stream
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
                if isinstance(data, list):  # RerunMulti: [(subpath, archetype), ...]
                    for sub, arch in data:
                        rr.log(f"{path}/{sub}", arch)
                else:
                    rr.log(path, data)
                # Pin the entity to its message frame so tf places it, as the bridge does.
                frame_id = getattr(obs.data, "frame_id", None)
                if frame_id and frame_id != attached and not isinstance(data, rr.Transform3D):
                    rr.log(path, rr.Transform3D(parent_frame=f"tf#/{frame_id}"))
                    attached = frame_id
                report(obs)

    rr.rerun_shutdown()  # flush + close the .rrd before opening it
    print(f"wrote {out}")
    if not no_gui:
        _open_viewer(out)
    return out
