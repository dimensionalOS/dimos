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

"""Stamp observations with poses pulled from another stream by nearest timestamp.

Some recorders store raw sensor streams (``lidar``, images) without baking the
trajectory into each frame — the pose lives in a separate odometry stream
(``odom``, ``fastlio_odometry``). PGO and the voxel rebuild skip pose-less
frames, so such a recording yields an empty map. :func:`pose_fill` re-attaches
poses by nearest-in-time match (via :meth:`Stream.align`) so those tools work
again. Frames stay in whatever coordinate frame they were stored in — only the
pose *metadata* is added.

:func:`pose_fill_db` runs the same fill while copying a whole SQLite dataset to
a new file, baking the pulled poses into the target stream.
"""

from __future__ import annotations

from collections.abc import Iterable
from pathlib import Path
import shlex
from typing import TYPE_CHECKING, Any, cast

import typer

from dimos.memory.utils.time_window import RecordingWindow
from dimos.utils.data import generated_sibling, resolve_named_path, writable_data_path

# Heavy dimos imports are deferred (TYPE_CHECKING / inside functions) so that
# `dimos map --help` stays fast. See test_cli_startup.py.
if TYPE_CHECKING:
    from dimos.memory.backend import Backend
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.memory.stream import Stream
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Transform import Transform


def pose_fill(
    stream: Stream[Any],
    pose_stream: Stream[Any],
    *,
    tolerance: float = 0.1,
    mount: Transform | None = None,
) -> Stream[Any]:
    """Re-pose each observation in *stream* from the nearest entry in *pose_stream*.

    Pairs are formed by :meth:`Stream.align` (nearest ``|Δts| <= tolerance``);
    primaries with no match in tolerance are dropped. The pose is read from the
    matched pose observation's *payload* (``PoseStamped`` / ``Odometry`` / any
    object exposing ``.position`` + ``.orientation``) because pose-message
    streams carry the pose in the value, not the indexed pose columns. The
    target stream's payload stays lazy.

    *mount* composes a static child transform onto each source pose
    (``world_base ∘ mount``) before attaching — e.g. ``base_link →
    camera_optical`` so a base-frame odometry source yields an optical-frame
    image pose.
    """
    from dimos.memory.type.observation import _to_tuple
    from dimos.msgs.geometry_msgs.Quaternion import Quaternion
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.geometry_msgs.Vector3 import Vector3

    def _fill(pair_obs: Observation[Any]) -> Observation[Any]:
        primary, secondary = cast(
            "tuple[Observation[Any], Observation[Any]]", pair_obs.data
        )  # AlignedPair(primary, secondary)
        if mount is None:
            return primary.with_pose(secondary.data)
        x, y, z, qx, qy, qz, qw = cast("tuple[float, ...]", _to_tuple(secondary.data))
        world_base = Transform(translation=Vector3(x, y, z), rotation=Quaternion(qx, qy, qz, qw))
        return primary.with_pose(world_base + mount)

    return stream.align(pose_stream, tolerance=tolerance).map(_fill)


def _new_pose_fill_dest(dest_path: str | Path) -> Path:
    dest_p = writable_data_path(dest_path)
    if dest_p.exists() or dest_p.is_symlink():
        raise FileExistsError(
            f"{dest_p} already exists — refusing to append into it (stale rows would "
            "collide on ts). Delete it (and any -wal/-shm sidecars) first."
        )
    return dest_p


def _open_pose_fill_streams(
    src: SqliteStore,
    *,
    target: str,
    pose_source: str,
    streams: list[str] | None,
    seek: float,
    duration: float | None,
) -> tuple[RecordingWindow, Stream[Any], list[tuple[str, Stream[Any], Backend[Any]]]]:
    available = src.list_streams()
    names = streams if streams is not None else available
    if target not in names:
        raise ValueError(f"target stream {target!r} not in {names}")
    if pose_source not in available:
        raise ValueError(f"pose_source stream {pose_source!r} not found in source dataset")
    missing = sorted(set(names) - set(available))
    if missing:
        raise ValueError(f"streams not found in source dataset: {missing}")

    window = RecordingWindow.from_store(src, seek, duration)
    pose_s: Stream[Any] = window.apply(src.stream(pose_source)).order_by("ts")
    selected: list[tuple[str, Stream[Any], Backend[Any]]] = []
    for name in names:
        stream: Stream[Any] = src.stream(name)
        selected.append((name, stream, cast("Backend[Any]", stream._source)))
    return window, pose_s, selected


def _write_pose_fill(
    dest_p: Path,
    window: RecordingWindow,
    pose_s: Stream[Any],
    selected: list[tuple[str, Stream[Any], Backend[Any]]],
    *,
    target: str,
    tolerance: float,
) -> dict[str, int]:
    from dimos.memory.store.sqlite import stage_sqlite_output

    written: dict[str, int] = {}
    with stage_sqlite_output(dest_p) as dest:
        for name, src_stream, src_b in selected:
            dest_b = cast(
                "Backend[Any]", dest.stream(name, src_b.data_type, codec=src_b.codec)._source
            )

            # Re-posed observations for the target (ids preserved from source, so
            # the source blob still resolves); plain metadata for everything else.
            if name == target:
                rows: Iterable[Observation[Any]] = pose_fill(
                    window.apply(src_stream).order_by("ts"),
                    pose_s,
                    tolerance=tolerance,
                )
            else:
                rows = window.apply(src_stream).order_by("ts")

            scalar = src_b.data_type in (int, float)
            n = 0
            for obs in rows:
                blob = (
                    None
                    if scalar or src_b.blob_store is None
                    else src_b.blob_store.get(name, obs.id)
                )
                row_id = dest_b.metadata_store.insert(obs)
                if blob is not None:
                    assert dest_b.blob_store is not None
                    dest_b.blob_store.put(name, row_id, blob)
                n += 1
            commit = getattr(dest_b.metadata_store, "commit", None)
            if commit is not None:
                commit()
            written[name] = n
    return written


def pose_fill_db(
    src_path: str | Path,
    dest_path: str | Path,
    *,
    target: str = "lidar",
    pose_source: str = "odom",
    tolerance: float = 0.1,
    streams: list[str] | None = None,
    seek: float = 0.0,
    duration: float | None = None,
) -> dict[str, int]:
    """Copy a SQLite dataset to *dest_path*, baking *pose_source* poses into *target*.

    Every stream in *streams* (default: all streams in the source) is copied
    with its original payload type and codec. Blobs are copied **verbatim** —
    the encoded bytes are moved as-is, never decoded and re-encoded — so lossy
    codecs (e.g. jpeg images) keep their original quality. Only the *target*
    stream's pose metadata is rewritten, to the nearest *pose_source* pose (the
    rtree spatial index is rebuilt from it on insert). Returns a per-stream
    count of observations written.
    """
    from dimos.memory.store.sqlite import SqliteStore

    dest_p = _new_pose_fill_dest(dest_path)
    with SqliteStore(path=str(src_path), read_only=True) as src:
        window, pose_s, selected = _open_pose_fill_streams(
            src,
            target=target,
            pose_source=pose_source,
            streams=streams,
            seek=seek,
            duration=duration,
        )
        return _write_pose_fill(
            dest_p, window, pose_s, selected, target=target, tolerance=tolerance
        )


def main(
    dataset: str = typer.Argument(..., help="Source .db: bare name (cwd or data/) or path"),
    out: str | None = typer.Option(
        None, "--out", help="Output .db path (default: <dataset>_posed.db beside the source)"
    ),
    target: str = typer.Option("lidar", "--target", help="Stream to bake poses into"),
    pose_source: str = typer.Option(
        "odom", "--pose-source", help="Stream to read the nearest poses from"
    ),
    tolerance: float = typer.Option(0.1, "--tolerance", help="Max |Δts| for a pose match (s)"),
    streams: str | None = typer.Option(
        None, "--streams", help="Comma-separated subset of streams to copy (default: all)"
    ),
    seek: float = typer.Option(0.0, "--seek", help="Skip the first N seconds of the recording"),
    duration: float | None = typer.Option(
        None, "--duration", help="Use only N seconds from --seek (default: to the end)"
    ),
) -> None:
    """Copy a recording, baking nearest pose_source poses into the target stream."""
    import sqlite3

    from dimos.memory.cli.dataset import check_recording_output
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.memory.utils.sqlite import RecordingRegistryError

    names = [s.strip() for s in streams.split(",")] if streams else None
    try:
        src = resolve_named_path(dataset, ".db")
        store = SqliteStore(path=str(src), read_only=True)
    except (FileNotFoundError, RecordingRegistryError, sqlite3.DatabaseError) as exc:
        raise typer.BadParameter(str(exc), param_hint="DATASET") from exc

    with store:
        if out is not None:
            dest = Path(out)
            check_recording_output(src, dest, store=store)
            dest_p = _new_pose_fill_dest(dest)
        try:
            window, pose_s, selected = _open_pose_fill_streams(
                store,
                target=target,
                pose_source=pose_source,
                streams=names,
                seek=seek,
                duration=duration,
            )
        except (FileNotFoundError, RecordingRegistryError, sqlite3.DatabaseError) as exc:
            raise typer.BadParameter(str(exc), param_hint="DATASET") from exc

        if out is None:
            dest = generated_sibling(src.with_name(f"{src.stem}_posed.db"))
            check_recording_output(src, dest, store=store)
            dest_p = _new_pose_fill_dest(dest)
        print(f"pose-filling {src.name}: {target!r} <- nearest {pose_source!r} (±{tolerance}s)")
        try:
            written = _write_pose_fill(
                dest_p, window, pose_s, selected, target=target, tolerance=tolerance
            )
        except (FileNotFoundError, RecordingRegistryError, sqlite3.DatabaseError) as exc:
            raise typer.BadParameter(str(exc), param_hint="DATASET") from exc
    for name, n in written.items():
        print(f"  {name}: {n}")
    print(f"wrote {dest}")
    command = shlex.join(["dimos", "mem", "summary", str(dest.resolve())])
    print(f"now run: {command}")


if __name__ == "__main__":
    typer.run(main)
