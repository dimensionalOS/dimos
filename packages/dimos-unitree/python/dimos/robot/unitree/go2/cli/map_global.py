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

from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator
import math
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

import typer

from dimos.memory.utils.time_window import RecordingWindow
from dimos.utils.executable import find_executable, spawn_detached
from dimos.visualization.rerun.constants import require_rerun

if TYPE_CHECKING:
    from dimos.mapping.relocalization.utils import MapTag
    from dimos.memory.stream import Stream
    from dimos.memory.tf import StreamTF
    from dimos.memory.type.observation import Observation
    from dimos.msgs.geometry_msgs.Transform import Transform
    from dimos.msgs.sensor_msgs.Image import Image
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
    from dimos.navigation.go2.loop_closure.pgo import PoseGraph

PATH_THICKNESS = 0.01
# Pin pattern (from dimos/memory/vis/space/rerun.py): thin vertical line
# from each marker with the label floating at the top so multi-marker
# labels never overlap the boxes.
MARKER_STEM = 1.0

# Conventional world frames tried in order when --frame isn't given.
_WORLD_FRAMES = ("world", "map", "odom")


def _detect_world(tf_buf: Any, cloud_frame: str, ts: float) -> str | None:
    """Pick the first conventional world frame that resolves the cloud frame via tf."""
    if cloud_frame in _WORLD_FRAMES:
        return cloud_frame
    if tf_buf is not None:
        for cand in _WORLD_FRAMES:
            if tf_buf.get(cand, cloud_frame, time_point=ts) is not None:
                return cand
    return None


def _log_markers(
    prefix: str,
    centers: list[tuple[float, float, float]],
    quats: list[tuple[float, float, float, float]],
    *,
    fill_half: list[tuple[float, float, float]],
    outline_half: list[tuple[float, float, float]],
    colors: list[tuple[int, int, int]],
    labels: list[str],
) -> None:
    """Render per-marker fill + outline + pin-stem + label as four static entities."""
    import rerun as rr

    n = len(centers)
    pin_strips = [[(cx, cy, cz), (cx, cy, cz + MARKER_STEM)] for (cx, cy, cz) in centers]
    label_positions = [(cx, cy, cz + MARKER_STEM + 0.01) for (cx, cy, cz) in centers]
    rr.log(
        f"{prefix}/fill",
        rr.Boxes3D(
            centers=centers,
            half_sizes=fill_half,
            quaternions=quats,
            colors=colors,
            fill_mode=rr.components.FillMode.Solid,
        ),
        static=True,
    )
    rr.log(
        f"{prefix}/outline",
        rr.Boxes3D(
            centers=centers,
            half_sizes=outline_half,
            quaternions=quats,
            colors=[(255, 255, 255)] * n,
            fill_mode=rr.components.FillMode.MajorWireframe,
            radii=0.002,
        ),
        static=True,
    )
    rr.log(
        f"{prefix}/pin",
        rr.LineStrips3D(strips=pin_strips, colors=colors, radii=[0.005]),
        static=True,
    )
    rr.log(
        f"{prefix}/label",
        rr.Points3D(positions=label_positions, labels=labels, colors=colors, radii=[0.001] * n),
        static=True,
    )


def _accumulate(
    obs_iter: Iterable[Observation[PointCloud2]],
    *,
    voxel: float,
    block_count: int,
    device: str,
    graph: PoseGraph | None = None,
    register: Callable[[Observation[Any]], Transform | None] | None = None,
    carve_columns: bool = False,
    progress_cb: Callable[[Observation[Any]], None] | None = None,
) -> PointCloud2 | None:
    """Accumulate a voxel map from `obs_iter`, optionally PGO-correcting each frame.

    ``register`` maps each observation to the transform lifting its cloud into
    the world frame; ``None`` means no transform is available and the frame is
    skipped. With ``register=None`` all clouds are assumed world-registered.

    Returns the final ``PointCloud2`` (or ``None`` if the input was empty).
    Disposal of the underlying ``VoxelGrid`` is handled by ``VoxelMapTransformer``.
    """
    from dimos.mapping.voxels.module import VoxelMapTransformer

    def prepared() -> Iterable[Observation[PointCloud2]]:
        for obs in obs_iter:
            if progress_cb is not None:
                progress_cb(obs)
            if len(obs.data) == 0:
                continue
            # sensor->world via `register`, unless the clouds are already
            # world-registered. graph adds the PGO correction on top
            # (correction ∘ tf), applied after the registration.
            tf: Transform | None = None
            if register is not None:
                tf = register(obs)
                if tf is None:
                    continue
            if graph is not None:
                if obs.pose_tuple is None:
                    continue
                correction = graph.correction_at(obs.ts)
                tf = correction if tf is None else correction + tf
            yield obs if tf is None else obs.derive(data=obs.data.transform(tf))

    vmt = VoxelMapTransformer(
        emit_every=0,  # batch mode: emit once on exhaustion
        voxel_size=voxel,
        block_count=block_count,
        device=device,
        carve_columns=carve_columns,
    )
    result = next(iter(vmt(iter(prepared()))), None)
    return result.data if result is not None else None


def _tag_map(
    detections: Stream[Detection3DArray],
    tf_buf: StreamTF,
    world: str,
    body_frame: str,
    graph: PoseGraph,
) -> tuple[dict[str, MapTag], list[str]]:
    """Each tag placed in the PGO map from every sighting of it, and the ids of the tags seen but not placed."""
    from dimos.mapping.relocalization.fiducial_relocalizer import Sighting, build_tag_map
    from dimos.mapping.relocalization.modules.fiducial_relocalization import (
        Config as TagModuleConfig,
    )
    from dimos.mapping.relocalization.utils import MapTag, sightings_of, tag_id

    config = TagModuleConfig()
    sightings: list[Sighting] = []
    sizes: dict[str, float] = {}
    for obs in detections:
        msg = obs.data
        if not msg.detections_length:
            continue
        found = sightings_of(
            msg,
            tf_buf,
            world,
            body_frame,
            config.tf_tolerance_s,
            config.mount_tf_tolerance_s,
            config.turn_span_s,
        )
        if found is None:
            continue
        correction = graph.correction_at(msg.ts)
        sightings += [
            sighting._replace(live_to_tag=correction + sighting.live_to_tag) for sighting in found
        ]
        for detection in msg.detections[: msg.detections_length]:
            sizes[tag_id(detection)] = detection.bbox.size.x
    poses = build_tag_map(sightings, config.fiducials)
    tags = {tag_id: MapTag(pose, sizes[tag_id]) for tag_id, pose in poses.items()}
    return tags, [tag_id for tag_id in sorted(sizes) if tag_id not in tags]


def _world_frames(
    obs_iter: Iterable[Observation[PointCloud2]],
    register: Callable[[Observation[Any]], Transform | None] | None,
) -> Iterator[tuple[PointCloud2, Any]]:
    """Each frame lifted into the world frame and stamped with its observation time, with its pose."""
    for obs in obs_iter:
        tf = register(obs) if register is not None else None
        if register is not None and tf is None:
            continue
        cloud = obs.data if tf is None else obs.data.transform(tf)
        cloud.ts = obs.ts
        yield cloud, obs.pose


def _denoise(cloud: PointCloud2 | None) -> PointCloud2 | None:
    """Statistical outlier removal via o3d; drops sparse floaters, keeps colors."""
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

    if cloud is None or len(cloud.pointcloud.points) < 20:
        return cloud
    clean, _ = cloud.pointcloud_tensor.remove_statistical_outliers(nb_neighbors=20, std_ratio=2.0)
    return PointCloud2(pointcloud=clean, frame_id=cloud.frame_id, ts=cloud.ts)


def _log_reconstruction(
    *,
    voxel: float,
    global_map: PointCloud2 | None,
    path: list[tuple[float, float, float]],
    pgo_map: PointCloud2 | None,
    full_pgo_map: PointCloud2 | None,
    pgo_path: list[tuple[float, float, float]],
    graph: PoseGraph | None,
    marker_dets: list[Observation[Any]],
    marker_size: float,
    bottom_cutoff: float | None = None,
) -> None:
    """Log maps, paths, the PGO graph, and markers to the active rerun recording."""
    import rerun as rr
    import rerun.blueprint as rrb

    from dimos.memory.vis.color import Color
    from dimos.msgs.geometry_msgs.Transform import Transform

    rr.send_blueprint(rrb.Blueprint(rrb.Spatial3DView(origin="world")))
    if global_map is not None:
        rr.log(
            "world/raw_map/pointcloud",
            global_map.to_rerun(voxel_size=voxel / 2, bottom_cutoff=bottom_cutoff),
            static=True,
        )
    if path:
        rr.log(
            "world/raw_map/path",
            rr.LineStrips3D(strips=[path], colors=[[231, 76, 60]], radii=[PATH_THICKNESS]),
            static=True,
        )
    if pgo_map is not None:
        rr.log(
            "world/pgo_map/pointcloud",
            pgo_map.to_rerun(voxel_size=voxel / 2, bottom_cutoff=bottom_cutoff),
            static=True,
        )
    if full_pgo_map is not None:
        rr.log(
            "world/full_pgo_map/pointcloud",
            full_pgo_map.to_rerun(voxel_size=voxel / 2, bottom_cutoff=bottom_cutoff),
            static=True,
        )
    if pgo_path:
        rr.log(
            "world/pgo_map/path",
            rr.LineStrips3D(strips=[pgo_path], colors=[[255, 255, 255]], radii=[PATH_THICKNESS]),
            static=True,
        )
        rr.log(
            "world/pgo_map/pgo/keyframes",
            rr.Points3D(positions=pgo_path, colors=[[255, 0, 0]], radii=[0.025]),
            static=True,
        )
    if graph is not None and graph.loops:
        loop_strips = [
            [
                (lc.source.translation.x, lc.source.translation.y, lc.source.translation.z),
                (lc.target.translation.x, lc.target.translation.y, lc.target.translation.z),
            ]
            for lc in graph.loops
        ]
        rr.log(
            "world/pgo_map/pgo/loop_closures",
            rr.LineStrips3D(strips=loop_strips, colors=[[231, 76, 60]], radii=[0.025]),
            static=True,
        )
    if marker_dets:
        half = marker_size / 2.0
        n = len(marker_dets)
        fill_half = [(half, half, 0.005)] * n
        # Outline sits just outside the fill so both stay visible.
        outline_bump = marker_size * 0.05
        outline_half = [(half + outline_bump, half + outline_bump, 0.006)] * n
        raw_centers = [(d.data.center.x, d.data.center.y, d.data.center.z) for d in marker_dets]
        raw_quats = [
            (d.data.orientation.x, d.data.orientation.y, d.data.orientation.z, d.data.orientation.w)
            for d in marker_dets
        ]
        # One entry per tracked marker session, color stable per track_id.
        colors = [
            Color.from_cmap("tab10", (d.data.track_id % 10) / 10.0).rgb_u8() for d in marker_dets
        ]
        labels = [f"track={d.data.track_id} id={d.data.marker_id}" for d in marker_dets]

        _log_markers(
            "world/raw_map/markers",
            raw_centers,
            raw_quats,
            fill_half=fill_half,
            outline_half=outline_half,
            colors=colors,
            labels=labels,
        )

        if graph is not None:
            # PGO-correct each raw marker pose: lift it from world_raw into
            # world_corrected so it lines up with pgo_map.
            pgo_centers: list[tuple[float, float, float]] = []
            pgo_quats: list[tuple[float, float, float, float]] = []
            for d in marker_dets:
                raw_tf = Transform(
                    translation=d.data.center,
                    rotation=d.data.orientation,
                    frame_id="world",
                    child_frame_id=f"marker_{d.data.marker_id}",
                    ts=d.ts,
                )
                corrected = graph.correct(raw_tf)
                pgo_centers.append(
                    (corrected.translation.x, corrected.translation.y, corrected.translation.z)
                )
                pgo_quats.append(
                    (
                        corrected.rotation.x,
                        corrected.rotation.y,
                        corrected.rotation.z,
                        corrected.rotation.w,
                    )
                )
            _log_markers(
                "world/pgo_map/markers",
                pgo_centers,
                pgo_quats,
                fill_half=fill_half,
                outline_half=outline_half,
                colors=colors,
                labels=labels,
            )


def main(
    dataset: str = typer.Argument(..., help="Dataset .db: bare name (cwd or data/) or path"),
    lidar_stream: str = typer.Option(
        "lidar", "--lidar", help="Lidar point-cloud stream to reconstruct"
    ),
    seek: float = typer.Option(0.0, "--seek", help="Skip the first N seconds of the recording"),
    duration: float | None = typer.Option(
        None, "--duration", help="Use only N seconds from --seek (default: to the end)"
    ),
    voxel: float = typer.Option(0.05, "--voxel", help="Voxel size for the rebuild"),
    device: str = typer.Option(
        "CUDA:0", "--device", help="Open3D compute device (e.g. CUDA:0, CPU:0)"
    ),
    pgo: bool = typer.Option(
        False,
        "--pgo",
        help="Run pose graph optimization and rebuild from spatially-deduped frames",
    ),
    pgo_tol: float = typer.Option(
        0.3,
        "--pgo-tol",
        help="Spatial dedup tolerance (meters); applies to both raw and --pgo maps. 0 disables dedup (keep every frame)",
    ),
    block_count: int = typer.Option(
        2_000_000, "--block-count", help="VoxelBlockGrid capacity (raw and PGO rebuilds)"
    ),
    export: bool = typer.Option(
        False,
        "--export",
        help="Export the keyframe pose graph to ./<dataset>.map.db in cwd (unitree-go2 --map-file)",
    ),
    export_cloud: bool = typer.Option(
        False,
        "--export-cloud",
        help="Write the PGO map to ./<dataset>_map.db under --map-name, a relocalization premap (implies --pgo). "
        "Tags in the --detections stream are placed in it and written as its tag map",
    ),
    map_name: str = typer.Option(
        "v1",
        "--map-name",
        help="Name the exported map is written under, as the relocalizer's frame map/<name>",
    ),
    detections_stream: str = typer.Option(
        "detections", "--detections", help="Tag detections stream for --export-cloud's tag map"
    ),
    full_pgo: bool = typer.Option(
        False,
        "--full-pgo",
        help="Also build a full-replay PGO map (every frame) for comparison (implies --pgo)",
    ),
    out: Path | None = typer.Option(
        None, "--out", help="Output .rrd path (default: ./<dataset>.rrd)"
    ),
    no_gui: bool = typer.Option(False, "--no-gui", help="Write the .rrd but don't launch rerun"),
    frame: str | None = typer.Option(
        None,
        "--frame",
        help="World frame to register clouds into. Default: auto-detect — the "
        "first of 'world', 'map', 'odom' that resolves the cloud frame via the "
        "dataset's tf stream. Clouds whose frame_id differs from it are "
        "registered via tf; clouds already in it pass through verbatim.",
    ),
    body_frame: str = typer.Option(
        "base_link",
        "--body-frame",
        help="The robot frame odometry places in the world frame. Tags are placed through it: "
        "the camera's mount on it is taken as fixed.",
    ),
    tf_tolerance: float | None = typer.Option(
        None,
        "--tf-tolerance",
        help="Max |Δts| (s) for tf lookups; default unlimited (nearest message), "
        "which also serves static/rarely-published transforms",
    ),
    carve: bool = typer.Option(
        False,
        "--carve/--no-carve",
        help="Column carving: keep only the latest frame's points per (X,Y) column. "
        "Off by default (full 3D accumulation); on collapses vertical structure "
        "(stairs, revisited columns) to the most recent observation.",
    ),
    markers: bool = typer.Option(
        False,
        "--markers",
        help="Detect AprilTag markers in color_image and overlay them in rerun",
    ),
    camera_info: Path | None = typer.Option(
        None,
        "--camera-info",
        help="YAML calibration file for --markers; defaults to Go2 builtin",
    ),
    image_pose: str | None = typer.Option(
        None,
        "--image-pose",
        help="Re-pose color_image from this stream's pose (composed with the camera "
        "optical mount) before marker detection, instead of the image's stored pose",
    ),
    marker_size: float = typer.Option(
        0.1, "--marker-size", help="Physical marker edge length in meters (--markers only)"
    ),
    marker_inverted: bool = typer.Option(
        False,
        "--marker-inverted",
        help="Also detect colour-inverted (light-on-dark) markers, e.g. a 3D print "
        "whose filaments were swapped",
    ),
    marker_max_speed: float = typer.Option(
        0.5,
        "--marker-max-speed",
        help="Skip frames where robot is moving faster than this (m/s); 0 disables",
    ),
    marker_max_rot_rate: float = typer.Option(
        50.0,
        "--marker-max-rot-rate",
        help="Skip frames where robot is rotating faster than this (deg/s); 0 disables",
    ),
    marker_quality_window: float = typer.Option(
        0.1,
        "--marker-quality-window",
        help="Sharpest-frame window for marker detection (s)",
    ),
    marker_smoothing: float = typer.Option(
        7.5,
        "--marker-smoothing",
        help="Sliding-window track buffer for marker pose averaging (s); 0 disables (one box per raw detection)",
    ),
    bottom_cutoff: float | None = typer.Option(
        None,
        "--bottom-cutoff",
        help="Drop global-map points below this Z (m) when rendering; e.g. 0 strips the floor",
    ),
    denoise: bool = typer.Option(
        False,
        "--denoise",
        help="Statistical outlier removal on the finished maps (o3d, nb_neighbors=20, "
        "std_ratio=2.0): drops sparse floaters before rendering/export",
    ),
) -> None:
    """Rebuild a voxel map from a recorded SQLite dataset, write a .rrd, and open it in rerun.

    The detached viewer stays open after this command exits.
    Close the viewer window separately; Ctrl+C and dimos stop will not close it.
    """
    require_rerun("dimos map global")
    import rerun as rr

    from dimos.memory.cli.dataset import open_store, resolve_dataset
    from dimos.memory.transform import QualityWindow, SpeedLimit
    from dimos.memory.utils.progress import progress
    from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
    from dimos.msgs.sensor_msgs.Image import Image
    from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
    from dimos.navigation.go2.loop_closure.pgo import PGO, PGOKwargs
    from dimos.navigation.go2.loop_closure.pgo_map import LIVE_PGO
    from dimos.perception.fiducial.marker_transformer import DetectMarkers
    from dimos.robot.unitree.go2.connection import BASE_TO_OPTICAL, _camera_info_static
    from dimos.visualization.rerun.init import rerun_init

    db_path = resolve_dataset(dataset)
    store = open_store(db_path, read_only=True)
    if out is None:
        out = Path.cwd() / f"{db_path.stem}.rrd"
    if export_cloud or full_pgo:
        pgo = True

    window = RecordingWindow.from_store(store, seek, duration)
    lidar = None
    total = 0
    first_obs = None
    if lidar_stream in store.streams:
        lidar = window.apply(store.stream(lidar_stream, PointCloud2))
        print(lidar.summary())
        total = lidar.count()
        first_obs = next(iter(lidar), None)

    # Register clouds into the world frame via the dataset's tf stream. Clouds
    # already stamped with the world frame pass through verbatim; sensor-frame
    # clouds with no tf lookup are dropped. Stored per-frame poses are never
    # used for registration, only as trajectory metadata (dedup/path) when
    # the tf stream can't provide a position.
    from dimos.memory.tf import StreamTF

    tf_buf = StreamTF.from_store(store)
    # Streams are homogeneous: read the cloud frame from the first observation.
    cloud_frame: str | None = first_obs.data.frame_id if first_obs is not None else None

    world = frame
    if world is None and first_obs is not None and cloud_frame is not None:
        world = _detect_world(tf_buf, cloud_frame, first_obs.ts)
        if world is None:
            frames = tf_buf.get_frames() if tf_buf is not None else set()
            known = ", ".join(sorted(frames)) or "dataset has no tf stream"
            raise typer.BadParameter(
                f"none of {', '.join(_WORLD_FRAMES)} resolves {cloud_frame!r} clouds; "
                f"pass --frame (tf frames: {known})",
                param_hint="--frame",
            )
    if world is None:
        world = "world"  # empty lidar stream; the frame is moot

    # Registration: sensor-frame clouds get a per-frame tf lookup lifting them
    # into the world frame (frames with no tf answer are dropped); clouds
    # already stamped with the world frame accumulate verbatim (register=None).
    register: Callable[[Observation[Any]], Transform | None] | None = None
    if first_obs is not None and cloud_frame is not None and cloud_frame != world:
        # Fail fast when registration is impossible: probe the first cloud's
        # timestamp (unbounded tolerance: "possible at all", not "in range").
        probe = (
            tf_buf.get(world, cloud_frame, time_point=first_obs.ts) if tf_buf is not None else None
        )
        if tf_buf is None or probe is None:
            frames = tf_buf.get_frames() if tf_buf is not None else set()
            known = ", ".join(sorted(frames)) or "dataset has no tf stream"
            raise typer.BadParameter(
                f"cannot register {cloud_frame!r} clouds into {world!r} (tf frames: {known})",
                param_hint="--frame",
            )
        print(f"registering clouds {world!r} ← {cloud_frame!r} via tf")
        buf = tf_buf

        def _register(obs: Observation[Any]) -> Transform | None:
            return buf.get(world, obs.data.frame_id, time_point=obs.ts, time_tolerance=tf_tolerance)

        register = _register
    elif cloud_frame is not None:
        print(f"clouds already in world frame {world!r}; accumulating verbatim")
        print("warning: trajectory positions come from stored obs.pose (old dataset)")

    def _position(obs: Observation[Any]) -> tuple[float, float, float] | None:
        """Trajectory position for dedup/path: registration tf, else the stored pose."""
        if register is not None:
            tf = register(obs)
            if tf is None:
                return None
            return (tf.translation.x, tf.translation.y, tf.translation.z)
        pose = obs.pose
        # placeholder poses, skipped as `PGO` skips them
        if pose is not None and not (pose.position.is_zero() or pose.orientation.is_zero()):
            return (pose.position.x, pose.position.y, pose.position.z)
        return None

    # Spatial dedup: bucket frames by 3D cell using the trajectory position,
    # keep the latest per cell. Shared by raw and PGO rebuilds. Doesn't touch
    # obs.data so it stays cheap (no pointcloud loading). With pgo_tol<=0 the
    # bucketing is disabled (frames keyed by index). A world-frame cloud
    # recorded without a pose is already registered, so it is kept too:
    # unbucketed and off the path, as it has no position.
    seen: dict[Any, tuple[Observation[Any], tuple[float, float, float] | None]] = {}
    for i, obs in enumerate(lidar or ()):
        pos = _position(obs)
        if pos is None and (register is not None or obs.pose_tuple is not None):
            continue  # no tf to register it, or a placeholder pose
        if pos is not None and pgo_tol > 0:
            # math.floor so negative coords bucket consistently; int() truncates
            # toward zero and silently folds -0.5 and 0.5 into the same cell.
            key: Any = (
                math.floor(pos[0] / pgo_tol),
                math.floor(pos[1] / pgo_tol),
                math.floor(pos[2] / pgo_tol),
            )
        else:
            key = i
        seen[key] = (obs, pos)

    n_kept = len(seen)
    pct = 100 * n_kept / total if total else 0
    if pgo_tol > 0:
        print(f"dedup: kept [{n_kept}/{total}] frames ({pct:.1f}%) at tol={pgo_tol}m")
    else:
        print(f"dedup: disabled, kept [{n_kept}/{total}] frames")

    # Dict insertion order = lidar iteration order = chronological.
    kept = [obs for obs, _ in seen.values()]
    path: list[tuple[float, float, float]] = [pos for _, pos in seen.values() if pos is not None]

    pgo_map = None
    pgo_path: list[tuple[float, float, float]] = []
    graph: PoseGraph | None = None
    if pgo and lidar is not None and total:
        print("running PGO twopass map...")
        with progress(total, "pgo pass 1 (optimizing)") as bar:
            # keyframe like the live mapper, so a premap and a live run are one kind of graph
            live = cast("PGOKwargs", LIVE_PGO.model_dump())
            graph = lidar.tap(bar).transform(PGO(**live)).last().data

        pgo_path = [
            (kf.optimized.translation.x, kf.optimized.translation.y, kf.optimized.translation.z)
            for kf in graph.keyframes
        ]

        with progress(n_kept, "pgo pass 2 (rebuilding)") as bar:
            pgo_map = _accumulate(
                kept,
                voxel=voxel,
                block_count=block_count,
                device=device,
                graph=graph,
                register=register,
                carve_columns=carve,
                progress_cb=bar,
            )

    full_pgo_map = None
    if full_pgo and lidar is not None and total:
        assert graph is not None
        with progress(total, "full pgo (rebuilding)") as bar:
            full_pgo_map = _accumulate(
                lidar,
                voxel=voxel,
                block_count=block_count,
                device=device,
                graph=graph,
                register=register,
                carve_columns=carve,
                progress_cb=bar,
            )

    # Raw map: same dedup'd frames, no PGO correction.
    with progress(n_kept, "reconstructing global map") as bar:
        global_map = _accumulate(
            kept,
            voxel=voxel,
            block_count=block_count,
            device=device,
            register=register,
            carve_columns=carve,
            progress_cb=bar,
        )

    if denoise:
        print("denoising maps (statistical outlier removal)...")
        global_map = _denoise(global_map)
        pgo_map = _denoise(pgo_map)
        full_pgo_map = _denoise(full_pgo_map)

    marker_dets: list[Observation[Any]] = []
    if markers and "color_image" in store.streams:
        # Image observations in dimos recordings are stamped with
        # frame_id="camera_optical", so obs.pose is already optical-in-world
        # (verified: matches lidar_base_pose + BASE_TO_OPTICAL to ~1mm). With
        # --image-pose, swap that stored pose for a different source (e.g.
        # fastlio_odometry), composing the base→optical mount onto it first.
        color_image = window.apply(store.stream("color_image", Image))
        n_images = color_image.count()
        if image_pose is not None:
            from dimos.mapping.cli.pose_fill import pose_fill

            src_pose: Stream[Any] = window.apply(store.stream(image_pose))
            print(f"re-posing color_image from {image_pose!r} + camera optical mount")
            color_image = pose_fill(color_image, src_pose, tolerance=0.1, mount=BASE_TO_OPTICAL)
        cam_info = CameraInfo.from_yaml(str(camera_info)) if camera_info else _camera_info_static()
        xf = DetectMarkers(
            camera_info=cam_info,
            marker_length_m=marker_size,
            smoothing_window=marker_smoothing,
            detect_inverted=marker_inverted,
        )
        # Keep the sharpest frame per --marker-quality-window window, then
        # drop frames where the robot was moving (linear + rotational) faster
        # than the limits. Defaults match map_replay_marker.py so positions agree.
        with progress(n_images, "detecting markers") as bar:
            pipeline: Stream[Image] = color_image.tap(bar).transform(
                QualityWindow(lambda img: img.sharpness, window=marker_quality_window)
            )
            if marker_max_speed > 0:
                pipeline = pipeline.transform(
                    SpeedLimit(
                        max_mps=marker_max_speed,
                        max_dps=marker_max_rot_rate if marker_max_rot_rate > 0 else None,
                    )
                )
            all_dets = pipeline.transform(xf).to_list()
        if marker_smoothing > 0:
            # Keep only the latest emission per track_id, the most
            # averaged pose, drawn once per tracked marker session.
            by_track: dict[int, Observation[Any]] = {}
            for d in all_dets:
                by_track[d.data.track_id] = d
            marker_dets = list(by_track.values())
        else:
            marker_dets = all_dets
        unique_ids = sorted({obs.data.marker_id for obs in marker_dets})
        print(
            f"markers: {len(marker_dets)} entries from {len(all_dets)} raw detections "
            f"across {len(unique_ids)} unique ids {unique_ids}"
        )

    rerun_init("dimos map tool")
    rr.save(str(out))
    _log_reconstruction(
        voxel=voxel,
        global_map=global_map,
        path=path,
        pgo_map=pgo_map,
        full_pgo_map=full_pgo_map,
        pgo_path=pgo_path,
        graph=graph,
        marker_dets=marker_dets,
        marker_size=marker_size,
        bottom_cutoff=bottom_cutoff,
    )
    rr.rerun_shutdown()  # flush + close the .rrd before opening it
    print(f"wrote {out}")
    if no_gui:
        print(f"open with: rerun {out}")
    else:
        spawn_detached([find_executable("rerun") or "rerun", str(out)])

    if export_cloud and pgo_map is not None:
        from dimos.mapping.relocalization.utils import (
            map_cloud_stream,
            map_fiducials_stream,
            named_map_frame,
            save_fiducials,
        )
        from dimos.memory.store.sqlite import SqliteStore
        from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray

        out_path = Path.cwd() / f"{db_path.stem}_map.db"
        # The tags are worked out before the old map is removed, so a recording they cannot be read from leaves it be
        tags: dict[str, MapTag] = {}
        if graph is not None and tf_buf is not None and detections_stream in store.streams:
            detections: Stream[Detection3DArray] = store.stream(detections_stream)
            if detections.data_type is Detection3DArray:
                tags, left_out = _tag_map(
                    window.apply(detections), tf_buf, world, body_frame, graph
                )
                print(f"tags: placed {sorted(tags)}, left out {left_out} (too few or unsteady)")
            else:
                held = getattr(detections.data_type, "__name__", "another type")
                print(f"tags: none, {detections_stream} holds {held}, not tag detections")
        out_path.unlink(missing_ok=True)
        # A .db stream name is a SQL identifier, so no slashes
        stream = map_cloud_stream(map_name, slashed=False)
        with SqliteStore(path=str(out_path)) as map_store:
            map_store.stream(stream, PointCloud2).append(pgo_map, ts=pgo_map.ts or 0.0)
        if tags:
            for tag in tags.values():
                tag.pose.frame_id = named_map_frame(map_name)
            save_fiducials(str(out_path), map_fiducials_stream(map_name), tags)
        print(
            f"wrote {out_path} ({stream}, frame {named_map_frame(map_name)}), "
            f"use with run relocalize-mid360 --map-file {out_path.name}"
        )

    if export:
        from dimos.navigation.go2.loop_closure.pgo_map import PGOMap
        from dimos.navigation.go2.loop_closure.premap import MAP_SUFFIX

        map_path = Path.cwd() / f"{db_path.stem}{MAP_SUFFIX}"
        print(f"exporting PGO graph to {map_path}...")
        # the live mapper over every frame, so a map built here is one the robot would build
        world_map = PGOMap(voxel_size=voxel)
        with progress(total, "pgo graph (keyframes)") as bar:
            lidar_frames = lidar.tap(bar) if lidar is not None else ()
            for cloud, pose in _world_frames(lidar_frames, register):
                world_map.add(cloud, pose)
        premap = world_map.joint_premap()
        world_map.dispose()
        if premap is None:
            print("no keyframes, no graph written")
        else:
            premap.save(map_path)
            print(
                f"wrote {map_path} ({len(premap)} keyframes, {len(premap.edges)} edges), "
                f"use with run unitree-go2 --map-file {map_path.name}"
            )


if __name__ == "__main__":
    typer.run(main)
