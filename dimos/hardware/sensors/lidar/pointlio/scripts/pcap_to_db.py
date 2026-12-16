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

"""
Usage:
    # Replay a published capture. The default database is written to the state directory.
    PCAP_PATH="d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap"
    python -m dimos.hardware.sensors.lidar.pointlio.scripts.pcap_to_db --pcap "$PCAP_PATH"

    # add to existing .db (a missing --db is fetched via get_data before falling
    # back to building from scratch; a missing --pcap is likewise fetched)
    DB="mem2.db"
    python -m dimos.hardware.sensors.lidar.pointlio.scripts.pcap_to_db --db "$DB"  --pcap "$PCAP_PATH"

    # A quick-look <db>.rrd (aggregated world lidar + pose path) is written next
    # to the db automatically. View it with:
    rerun "${DB%.db}.rrd"

One coordinator runs two autoconnected modules: the ``Mid360`` driver replays
the pcap through its own decode path and ``PointLio`` consumes the driver's cloud
and IMU streams. The ``--record`` transport recorder writes Point-LIO's odometry,
lidar and tf into the db, replacing those streams and keeping the rest. This
script just wires them and stops once the pcap has drained. Replay runs at
capture speed (Point-LIO is not deterministic), so runs differ.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import sqlite3
import sys
import tempfile
import time
from typing import TYPE_CHECKING, Any

from dimos.utils.data import generated_sibling, get_data, is_reference, writable_data_path

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.core.coordination.blueprints import MetaBlueprint
    from dimos.core.stream import Transport

# Poll the db on this cadence while the replay drains the pcap.
_POLL_SEC = 1.0
# Stop after the odom stream has been stagnant this long (pcap fully drained).
_STAGNANT_SEC = 5.0
# No odometry within this long after start = Point-LIO failed to come up (missing
# artifact, bad pcap, SLAM-init crash); bounds the poll loop. Generous to cover
# Point-LIO's IMU-init latency.
_STARTUP_TIMEOUT_SEC = 60.0
# Max |Δts| to match a lidar frame to an odometry pose when aggregating the .rrd.
_POSE_MATCH_TOL = 0.1
# db stream/table names (= Point-LIO's remapped output streams).
_ODOM_STREAM = "pointlio_odometry"
_LIDAR_STREAM = "pointlio_lidar"
_RECORDED_STREAMS = (_ODOM_STREAM, _LIDAR_STREAM, "tf")
# Extra seconds past the pcap's own duration before auto-stopping, when no
# explicit --max-sensor-sec is given.
_DRAIN_MARGIN_SEC = 4.0
# The recorder subscribes once the coordinator is built, before the driver streams.
_REPLAY_DELAY_SEC = 4.0

# Per-field PointLioConfig tuning, exposed as --flags. Each entry is
# (field, kind, help); kind is "float"/"int"/"bool"/"vec" or a tuple of choices.
# A flag's value defaults to None (= leave the config default) so only the ones
# passed end up in the override dict. dashes in the flag map to the field name.
_TUNING_FIELDS: tuple[tuple[str, Any, str], ...] = (
    # common
    ("con_frame", "bool", "accumulate multiple sweeps into one frame"),
    ("con_frame_num", "int", "sweeps per accumulated frame (con_frame)"),
    ("cut_frame", "bool", "split each sweep into time sub-frames"),
    ("cut_frame_time_interval", "float", "sub-frame interval (s) when cut_frame"),
    ("time_lag_imu_to_lidar", "float", "IMU->lidar clock offset (s)"),
    # preprocess
    ("scan_line", "int", "number of scan lines"),
    ("scan_rate", "int", "scan rate (Hz)"),
    ("blind", "float", "spherical min range (m); nearer points dropped"),
    ("point_filter_num", "int", "keep every Nth raw point (1 = all)"),
    # mapping
    ("use_imu_as_input", "bool", "IMU-as-input model (default robust IMU-as-output)"),
    ("prop_at_freq_of_imu", "bool", "propagate state at IMU frequency"),
    ("check_satu", "bool", "zero residuals on saturated IMU samples"),
    ("init_map_size", "int", "initial iVox map size"),
    ("space_down_sample", "bool", "voxel-downsample each scan (leaf = filter_size_surf)"),
    ("satu_acc", "float", "accel saturation threshold (g)"),
    ("satu_gyro", "float", "gyro saturation threshold (deg/s)"),
    ("acc_norm", "float", "IMU accel unit (1 = g, 9.81 = m/s^2)"),
    ("plane_thr", "float", "plane-fit residual threshold (m)"),
    ("filter_size_surf", "float", "pre-KF scan downsample leaf (m)"),
    ("filter_size_map", "float", "persistent map voxel leaf (m)"),
    ("ivox_grid_resolution", "float", "iVox local-map grid (m)"),
    (
        "ivox_nearby_type",
        ("center", "nearby6", "nearby18", "nearby26"),
        "iVox neighbour stencil",
    ),
    ("cube_side_length", "float", "map cube side length (m)"),
    ("det_range", "float", "max detection range (m)"),
    ("fov_degree", "float", "horizontal FOV (deg)"),
    ("imu_en", "bool", "use the IMU"),
    ("start_in_aggressive_motion", "bool", "skip the static IMU-init assumption"),
    ("extrinsic_est_en", "bool", "online-estimate the IMU->lidar extrinsic"),
    ("imu_time_inte", "float", "IMU integration step (s)"),
    ("lidar_meas_cov", "float", "lidar measurement covariance"),
    ("acc_cov_input", "float", "accel process cov (input model)"),
    ("vel_cov", "float", "velocity process covariance"),
    ("gyr_cov_input", "float", "gyro process cov (input model)"),
    ("gyr_cov_output", "float", "gyro process cov (output model)"),
    ("acc_cov_output", "float", "accel process cov (output model)"),
    ("b_gyr_cov", "float", "gyro-bias random-walk covariance"),
    ("b_acc_cov", "float", "accel-bias random-walk covariance"),
    ("imu_meas_acc_cov", "float", "accel measurement covariance"),
    ("imu_meas_omg_cov", "float", "gyro measurement covariance"),
    ("match_s", "float", "point-to-plane match scale"),
    ("gravity_align", "bool", "align initial gravity to -Z"),
    ("gravity", "vec", "gravity vector: x y z (m/s^2)"),
    ("gravity_init", "vec", "initial gravity estimate: x y z (m/s^2)"),
    ("extrinsic_t", "vec", "IMU->lidar translation: x y z (m)"),
    ("extrinsic_r", "vec", "IMU->lidar rotation: 9 values row-major"),
    # odometry
    ("publish_odometry_without_downsample", "bool", "publish odom per scan, no downsample"),
    ("odom_only", "bool", "odometry only, skip map publishing"),
)


def _add_tuning_args(parser: argparse.ArgumentParser) -> None:
    """Add a --flag per PointLioConfig tuning field (see _TUNING_FIELDS)."""
    group = parser.add_argument_group(
        "Point-LIO tuning",
        "Per-field PointLioConfig overrides; omit to keep the config default. "
        "These win over --config.",
    )
    for field, kind, help_text in _TUNING_FIELDS:
        flag = "--" + field.replace("_", "-")
        if kind == "bool":
            group.add_argument(
                flag,
                dest=field,
                default=None,
                action=argparse.BooleanOptionalAction,
                help=help_text,
            )
        elif kind == "int":
            group.add_argument(flag, dest=field, default=None, type=int, help=help_text)
        elif kind == "float":
            group.add_argument(flag, dest=field, default=None, type=float, help=help_text)
        elif kind == "vec":
            group.add_argument(
                flag, dest=field, default=None, type=float, nargs="+", help=help_text
            )
        else:
            group.add_argument(flag, dest=field, default=None, choices=kind, help=help_text)


def _cli_overrides(args: argparse.Namespace) -> dict[str, Any]:
    """Collect the explicitly-passed --tuning flags into a PointLioConfig override dict."""
    return {
        field: getattr(args, field)
        for field, _kind, _help in _TUNING_FIELDS
        if getattr(args, field, None) is not None
    }


def _pcap_sensor_span(pcap_path: Path) -> float:
    """Span (s) between the first and last packet of a classic little-endian pcap,
    walking only record headers (seeking past payloads). 0.0 if not parseable —
    the caller then falls back to stream-stagnation drain detection."""
    import struct

    try:
        with open(pcap_path, "rb") as handle:
            if handle.read(24)[:4] != b"\xd4\xc3\xb2\xa1":
                return 0.0
            first: float | None = None
            last = 0.0
            while True:
                header = handle.read(16)
                if len(header) < 16:
                    break
                ts_sec, ts_usec, incl_len, _orig = struct.unpack("<IIII", header)
                last = ts_sec + ts_usec / 1e6
                if first is None:
                    first = last
                handle.seek(incl_len, 1)
            return max(0.0, last - first) if first is not None else 0.0
    except OSError:
        return 0.0


def _odom_stats(db_path: Path, table: str) -> tuple[int, float, float]:
    """(count, min_ts, max_ts) for the odom table; zeros if absent."""
    if not db_path.exists():
        return 0, 0.0, 0.0
    con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, timeout=2.0)
    try:
        try:
            row = con.execute(f"SELECT COUNT(*), MIN(ts), MAX(ts) FROM '{table}'").fetchone()
        except sqlite3.OperationalError:
            return 0, 0.0, 0.0
        return row[0] or 0, row[1] or 0.0, row[2] or 0.0
    finally:
        con.close()


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> Any:
    import numpy as np

    return np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ]
    )


def _write_rrd(db_path: Path, odom_stream: str, lidar_stream: str, voxel: float) -> Path | None:
    """Aggregate the recorded lidar (registered into world via the nearest odometry
    pose) plus the pose path into a ``.rrd`` next to the db, for a quick look.

    Point-LIO publishes its cloud in the sensor/body frame, so each frame is
    transformed to world by its pose here, then voxel-deduped. Best-effort: any
    failure is non-fatal to the recording. Returns the .rrd path, or None."""
    import numpy as np
    import rerun as rr

    from dimos.memory.store.sqlite import SqliteStore
    from dimos.msgs.nav_msgs.Odometry import Odometry
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.visualization.rerun.init import rerun_init

    store = SqliteStore(path=str(db_path), read_only=True)
    try:
        odom = list(store.stream(odom_stream, Odometry).order_by("ts"))
        if not odom:
            return None
        ots = np.array([o.ts for o in odom])
        opos = np.array(
            [
                [
                    o.data.pose.pose.position.x,
                    o.data.pose.pose.position.y,
                    o.data.pose.pose.position.z,
                ]
                for o in odom
            ]
        )
        oquat = np.array(
            [
                [
                    o.data.pose.pose.orientation.x,
                    o.data.pose.pose.orientation.y,
                    o.data.pose.pose.orientation.z,
                    o.data.pose.pose.orientation.w,
                ]
                for o in odom
            ]
        )
        chunks = []
        for lid in store.stream(lidar_stream, PointCloud2).order_by("ts"):
            j = int(np.argmin(np.abs(ots - lid.ts)))
            if abs(ots[j] - lid.ts) > _POSE_MATCH_TOL:
                continue
            pts = np.asarray(lid.data.as_numpy()[0])[:, :3].astype(np.float64)
            if pts.shape[0] == 0:
                continue
            world = pts @ _quat_to_rot(*oquat[j]).T + opos[j]
            # Per-frame voxel-dedup to bound memory before the global merge.
            _, idx = np.unique(np.floor(world / voxel).astype(np.int64), axis=0, return_index=True)
            chunks.append(world[idx])
        if not chunks:
            return None
        allpts = np.concatenate(chunks)
        _, idx = np.unique(np.floor(allpts / voxel).astype(np.int64), axis=0, return_index=True)
        agg = allpts[idx].astype(np.float32)

        # Height gradient: hot pink (low) -> dark purple (high).
        z = agg[:, 2]
        zn = (z - z.min()) / ((z.max() - z.min()) + 1e-9)
        low = np.array([255, 20, 147], dtype=np.float64)
        high = np.array([60, 0, 80], dtype=np.float64)
        colors = (low * (1 - zn)[:, None] + high * zn[:, None]).astype(np.uint8)

        rrd = db_path.with_suffix(".rrd")
        rerun_init("pcap_to_db")
        rr.save(str(rrd))
        rr.log("world/map", rr.Points3D(positions=agg, colors=colors, radii=[voxel / 8]))
        rr.log(
            "world/path",
            rr.LineStrips3D(strips=[opos.astype(np.float32)], colors=[[231, 76, 60]], radii=[0.05]),
        )
        return rrd
    finally:
        store.stop()


def _build_blueprint(args: argparse.Namespace, overrides: dict[str, Any]) -> MetaBlueprint:
    """autoconnect(Mid360 pcap replay + PointLio), Point-LIO's outputs named for the db."""
    # Imported here so --help stays fast and free of the module stack.
    from dimos.core.coordination.blueprints import autoconnect
    from dimos.hardware.sensors.lidar.pointlio.module import PointLio
    from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio

    pointlio_kwargs: dict[str, Any] = dict(odom_freq=args.odom_freq)
    pointlio_kwargs.update(overrides)

    return autoconnect(
        mid360_for_pointlio(
            pcap=str(args.pcap_path), replay_rate=args.rate, replay_delay=_REPLAY_DELAY_SEC
        ),
        PointLio.blueprint(**pointlio_kwargs).remappings(
            [
                (PointLio, "odometry", _ODOM_STREAM),
                (PointLio, "lidar", _LIDAR_STREAM),
            ]
        ),
    ).global_config(n_workers=4, robot_model="mid360_pointlio_pcap_to_db")


def _record(
    args: argparse.Namespace, db_path: Path, overrides: dict[str, Any], max_sensor_sec: float
) -> bool:
    """Replay the pcap through Point-LIO, recording its streams into *db_path* until drained."""
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.memory.tap import TransportRecorder

    with SqliteStore(path=str(db_path)) as store:
        for name in set(_RECORDED_STREAMS).intersection(store.list_streams()):
            store.delete_stream(name)
        recorder = TransportRecorder(store, ",".join(_RECORDED_STREAMS))
        unsubscribes: list[Callable[[], None]] = []

        def tap(name: str, payload_type: type, transport: Transport[Any]) -> None:
            if (unsubscribe := recorder.tap(name, payload_type, transport)) is not None:
                unsubscribes.append(unsubscribe)

        coord = None
        try:
            coord = ModuleCoordinator.build(_build_blueprint(args, overrides))
            with coord.observe_transports(tap):
                return _poll_until_drained(db_path, _ODOM_STREAM, _LIDAR_STREAM, max_sensor_sec)
        finally:
            for unsubscribe in unsubscribes:
                unsubscribe()
            recorder.close()
            if coord is not None:
                coord.stop()


def _poll_until_drained(
    db_path: Path, odom_stream: str, lidar_stream: str, max_sensor_sec: float
) -> bool:
    """Block until the pcap drains or a cap is hit.

    False if Point-LIO never produced odometry within the startup timeout. Drain
    is detected on the lidar stream's latest timestamp going flat."""
    last_lidar_max: float | None = None
    first_max: float | None = None
    stagnant_since: float | None = None
    start_time = time.time()
    while True:
        time.sleep(_POLL_SEC)
        odom_cnt, odom_min, odom_max = _odom_stats(db_path, odom_stream)
        if odom_cnt == 0:
            # Stagnation timeout only arms once odometry exists, so bound the
            # no-output wait separately or a dead binary would hang forever.
            if time.time() - start_time > _STARTUP_TIMEOUT_SEC:
                print(
                    f"[pcap_to_db] no odometry after {_STARTUP_TIMEOUT_SEC:.0f}s — Point-LIO "
                    "failed to start (check the binaries and the pcap path).",
                    file=sys.stderr,
                    flush=True,
                )
                return False
            continue
        if first_max is None:
            first_max = odom_min
        if max_sensor_sec > 0 and (odom_max - first_max) >= max_sensor_sec:
            print(f"[pcap_to_db] reached --max-sensor-sec={max_sensor_sec:.1f}s", flush=True)
            return True
        _, _, lidar_max = _odom_stats(db_path, lidar_stream)
        if lidar_max <= 0.0:
            continue
        if lidar_max == last_lidar_max:
            if stagnant_since is None:
                stagnant_since = time.time()
            elif time.time() - stagnant_since > _STAGNANT_SEC:
                return True
        else:
            last_lidar_max = lidar_max
            stagnant_since = None


def _load_overrides(config: str) -> dict[str, Any]:
    """Load a YAML/JSON doc of PointLioConfig field overrides, e.g. {acc_cov_input: 0.3}."""
    if not config:
        return {}
    import yaml

    path = Path(config).expanduser().resolve()
    if not path.exists():
        raise FileNotFoundError(f"--config not found: {path}")
    data = yaml.safe_load(path.read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError(f"--config must be a mapping of PointLioConfig fields, got {type(data)}")
    return data


def _resolve_db_path(args: argparse.Namespace, pcap_path: Path) -> Path:
    """Append to a local database, making a writable copy of packaged data on first use."""
    if not args.db:
        return generated_sibling(pcap_path.with_suffix(".db"))
    source = Path(args.db).expanduser().absolute()
    if not source.exists():
        try:
            source = get_data(args.db)
        except FileNotFoundError:
            if is_reference(args.db):
                raise
            return source

    destination = generated_sibling(source)
    if destination != source and not destination.exists():
        # Publish only a complete copy. Concurrent attempts must preserve the first writer's DB.
        with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
            staged = Path(tmp) / destination.name
            shutil.copyfile(source, staged)
            try:
                destination.hardlink_to(staged)
            except FileExistsError:
                pass
    return destination


def _run(args: argparse.Namespace) -> int:
    pcap_path = Path(args.pcap).expanduser()
    if not pcap_path.exists():
        try:
            pcap_path = get_data(args.pcap)
        except (FileNotFoundError, RuntimeError, OSError) as exc:
            print(
                f"[pcap_to_db] pcap not found locally or via get_data: {args.pcap} ({exc})",
                file=sys.stderr,
            )
            return 2
    pcap_path = pcap_path.resolve()
    args.pcap_path = pcap_path
    db_path = writable_data_path(_resolve_db_path(args, pcap_path))
    db_path.parent.mkdir(parents=True, exist_ok=True)
    overrides = _load_overrides(args.config)
    overrides.update(_cli_overrides(args))  # --tuning flags win over --config

    # Default the stop bound to the pcap's own span plus a margin, so the run
    # ends shortly after the data does. --max-sensor-sec overrides.
    max_sensor_sec = args.max_sensor_sec
    if max_sensor_sec <= 0:
        span = _pcap_sensor_span(pcap_path)
        if span > 0:
            max_sensor_sec = span + _DRAIN_MARGIN_SEC

    print(
        f"[pcap_to_db] pcap={pcap_path.name} db={db_path.name} "
        f"({'append' if db_path.exists() else 'new'}) rate={args.rate} "
        f"stop_at={max_sensor_sec or 'drain'}",
        flush=True,
    )

    drained = _record(args, db_path, overrides, max_sensor_sec)

    o_cnt, o_min, o_max = _odom_stats(db_path, _ODOM_STREAM)
    if o_cnt == 0 or not drained:
        print("[pcap_to_db] no odometry recorded — check the run above", file=sys.stderr)
        return 1
    print(
        f"[pcap_to_db] done odom={o_cnt} ts=[{o_min:.3f}, {o_max:.3f}] span={o_max - o_min:.1f}s",
        flush=True,
    )
    if not args.no_rrd:
        try:
            rrd = _write_rrd(db_path, _ODOM_STREAM, _LIDAR_STREAM, args.voxel)
            if rrd is not None:
                print(f"[pcap_to_db] wrote {rrd.name} (aggregated lidar + pose path)", flush=True)
        except Exception as exc:  # viz is a non-fatal bonus
            print(f"[pcap_to_db] .rrd generation skipped ({exc})", file=sys.stderr, flush=True)
    return 0


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcap", help="Livox Mid-360 pcap capture")
    parser.add_argument(
        "--db",
        default=None,
        help="target memory SQLite db. Existing -> append/align; missing -> built from "
        "scratch. Published databases are copied to the state directory before appending. "
        "Omit to use <pcap>.db (in the state directory for a published capture).",
    )
    parser.add_argument(
        "--rate", type=float, default=1.0, help="replay-speed multiplier (default 1.0)"
    )
    parser.add_argument(
        "--odom-freq",
        type=float,
        default=30.0,
        help="upper limit on the Point-LIO odometry rate in Hz (default 30). "
        "One pose comes out per lidar scan, so a value above the scan rate changes nothing",
    )
    parser.add_argument(
        "--max-sensor-sec",
        type=float,
        default=0.0,
        help="stop after N sensor seconds (0 = whole pcap)",
    )
    parser.add_argument(
        "--no-rrd",
        action="store_true",
        help="skip writing the <db>.rrd quick-look (aggregated world lidar + pose path)",
    )
    parser.add_argument(
        "--voxel", type=float, default=0.2, help="voxel size (m) for the .rrd aggregated map"
    )
    # Hidden: a YAML/JSON doc of PointLioConfig overrides. The per-field
    # --tuning flags win over it.
    parser.add_argument("--config", default="", help=argparse.SUPPRESS)

    _add_tuning_args(parser)

    args = parser.parse_args(argv)
    if not args.pcap:
        parser.error("--pcap is required")
    return _run(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
