# Copyright 2026-2027 Dimensional Inc.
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


"""Local reconstruction commands. Keep COLMAP, USD and MuJoCo optional at CLI startup."""

from collections.abc import Iterator
from contextlib import contextmanager
from importlib import import_module, resources
import json
from pathlib import Path
import subprocess
import sys
from typing import TYPE_CHECKING, Any, Literal

from pydantic import TypeAdapter
import typer

if TYPE_CHECKING:
    from dimos.real2sim.survey.prepare import Calibration

app = typer.Typer(
    help="Calibrate video with landmarks, markers or LiDAR, author USD and validate views and colliders. Start with guide.",
    no_args_is_help=True,
)
_PHYSICS_HELP = "Stronger USD layer with measured physical properties."


@contextmanager
def _errors() -> Iterator[None]:
    try:
        yield
    except ImportError as exc:
        raise typer.BadParameter(f"Install dimos-real2sim on Python 3.12. {exc}") from exc
    except (ValueError, OSError) as exc:
        raise typer.BadParameter(str(exc)) from exc


@app.command()
def guide(reviewer: bool = False, video: bool = False) -> None:
    """Print the same installed reconstruction instructions the DimOS agent uses."""
    if video and reviewer:
        raise typer.BadParameter("Choose --video or --reviewer")
    guide_name = "video.txt" if video else "review.txt" if reviewer else "author.txt"
    path = resources.files("dimos.real2sim").joinpath("guides").joinpath(guide_name)
    typer.echo(path.read_text(encoding="utf-8"), nl=False)


def _intervals(path: Path | None) -> tuple[tuple[int, int], ...]:
    return (
        TypeAdapter(tuple[tuple[int, int], ...]).validate_json(path.read_bytes(), strict=True)
        if path
        else ()
    )


def _calibration(path: Path | None) -> "Calibration | None":
    if path is None:
        return None
    kind: type[Calibration] = import_module("dimos.real2sim.survey.prepare").Calibration
    return kind.model_validate_json(path.read_bytes())


@app.command(rich_help_panel="Survey and measurement")
def prepare(
    video: Path,
    lidar: Path,
    output: Path,
    calibration: Path | None = typer.Option(
        None, help="Sensor rig, optional anchors and common static features."
    ),
    hz: float = 3.0,
    max_size: int = typer.Option(
        0, help="Longest frame dimension. Zero preserves the source resolution."
    ),
    threads: int = 4,
    revisits: int = typer.Option(0, min=0, max=32),
    exclude: Path | None = None,
) -> None:
    """Align phone video or a registered capture with metric LiDAR. Writes evidence for authoring."""
    with _errors():
        survey = import_module("dimos.real2sim.survey.prepare")
        survey.prepare(
            video,
            lidar,
            output,
            calibration=_calibration(calibration),
            hz=hz,
            max_size=max_size,
            threads=threads,
            revisits=revisits,
            exclude=_intervals(exclude),
        )
        _survey_summary(output)


@app.command(rich_help_panel="Survey and measurement")
def prepare_video(
    capture: Path = typer.Argument(..., file_okay=False, exists=True),
    output: Path = typer.Argument(...),
    anchors: Path | None = typer.Option(None, help="Horizontal marker pair used by calibrate."),
    calibration: Path | None = typer.Option(
        None, help="Survey plan with anchors or world axes from capture/review.json."
    ),
) -> None:
    """Freeze a registered video in metres without a range scan."""
    with _errors():
        if (anchors is None) == (calibration is None):
            raise ValueError("Supply either --anchors or --calibration")
        survey = import_module("dimos.real2sim.survey.prepare")
        plan = (
            survey.Calibration(anchors=json.loads(anchors.read_bytes()))
            if anchors is not None
            else _calibration(calibration)
        )
        survey.prepare(capture, None, output, calibration=plan)
        _survey_summary(output)


def _survey_summary(output: Path) -> None:
    path = output / "survey.json"
    report = json.loads(path.read_bytes())
    alignment = report["alignment"]
    summary = {key: report[key] for key in ("registered", "fit", "extracted")}
    summary.update(alignment=alignment["method"], survey=str(path))
    if report["lidar_sha256"] is not None:
        summary["track_distance_m"] = alignment["sparse_track_distance_m"]
    elif "measurement" in alignment:
        summary["check_errors_m"] = alignment["measurement"]["check_errors_m"]
    else:
        summary["check_error_m"] = alignment["check_error_m"]
    typer.echo(json.dumps(summary, indent=2))


@app.command(rich_help_panel="Author and validate USD")
def check_views(
    video: Path,
    survey: Path,
    output: Path,
    capture: Path | None = typer.Option(None, help="Existing registered capture if it was reused."),
    neighbors: int = typer.Option(6, min=1, help="Fit images matched to each reserved view."),
) -> None:
    """Localize reserved intervals against the frozen survey for compare --check."""
    with _errors():
        module = import_module("dimos.real2sim.survey.check_views")
        result = module.check_views(video, survey, output, capture=capture, neighbors=neighbors)
        typer.echo(json.dumps(result, indent=2))


@app.command(rich_help_panel="Survey and measurement")
def ties(
    capture: Path,
    lidar: Path,
    output: Path,
    calibration: Path | None = typer.Option(
        None, help="Calibration to edit, including any LiDAR rig."
    ),
    max_points: int = typer.Option(750000, min=1, help="Maximum number of displayed LiDAR points."),
) -> None:
    """Pair original fit photos with LiDAR in an offline editor. Export JSON for prepare."""
    with _errors():
        inspection = import_module("dimos.real2sim.scenes.survey_review")
        report = inspection.tie_points(
            capture, lidar, output, calibration=_calibration(calibration), max_points=max_points
        )
        typer.echo(
            f"{len(report['frames'])} fit images, {report['displayed']} returns. "
            f"Open {output / 'index.html'} and save the calibration."
        )


@app.command("inspect", rich_help_panel="Survey and measurement")
def inspect_survey(
    survey: Path,
    output: Path,
    scene: Path | None = None,
    capture: Path | None = None,
    max_points: int = typer.Option(
        750000, min=1, help="Display samples only. Measurements still use all returns."
    ),
    views: int = typer.Option(
        8, min=1, help="Evenly spaced fit views to include at full resolution."
    ),
) -> None:
    """Inspect alignment in 3D, measure points and overlay imported collision shapes offline."""
    with _errors():
        inspection = import_module("dimos.real2sim.scenes.survey_review")
        report = inspection.inspect_survey(
            survey, output, scene=scene, capture=capture, max_points=max_points, views=views
        )
        typer.echo(json.dumps({k: v for k, v in report.items() if k != "views"}, indent=2))


@app.command(rich_help_panel="Survey and measurement")
def markers(
    capture: Path,
    calibration: Path,
    output: Path,
    family: str = typer.Option(..., help="OpenCV ArUco dictionary, such as DICT_4X4_50."),
    ids: list[int] = typer.Option(..., "--id", help="Repeat for each printed ID."),
) -> None:
    """Measure all four sides of each visible marker using fixed fit cameras and no width prior."""
    with _errors():
        solver = import_module("dimos.real2sim.survey.calibration")
        photos = solver.PhotoSet.load(capture, calibration)
        observations = solver.measure_markers(capture, photos, family, tuple(ids))
        report = {k: v.model_dump() for k, v in observations.items()}
        with output.open("x") as stream:
            stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")
        typer.echo(json.dumps({k: m.sides_m for k, m in observations.items()}))


@app.command(rich_help_panel="Survey and measurement")
def measure(
    points: Path,
    kind: Literal["plane", "footprint", "arc", "faces", "clusters"],
    low: tuple[float, float, float] | None = None,
    high: tuple[float, float, float] | None = None,
    normal: tuple[float, float, float] = (0, 0, 1),
    resolution_m: float = typer.Option(
        0.005, help="Face resolution or horizontal clustering radius in metres."
    ),
    count: int = typer.Option(8, min=1, help="Number of parallel faces or clusters to report."),
) -> None:
    """Group a selection or fit a plane, footprint, circular arc or parallel faces in metres."""
    with _errors():
        cloud, _ = import_module("dimos.real2sim.survey.lidar").read_lidar(points)
        geometry = import_module("dimos.real2sim.survey.measure")
        if low is not None and high is not None:
            cloud = geometry.crop(cloud, low, high)
        elif low is not None or high is not None:
            raise ValueError("Select a region with both --low and --high")
        if kind == "clusters":
            groups = geometry.clusters(cloud, resolution_m)
            bounds = [
                dict(samples=len(group), low=group.min(0).tolist(), high=group.max(0).tolist())
                for group in groups[:count]
            ]
            typer.echo(json.dumps(bounds, indent=2))
        elif kind == "faces":
            faces = geometry.parallel_faces(cloud, normal, resolution_m=resolution_m)
            typer.echo(json.dumps([f.model_dump() for f in faces[:count]], indent=2))
        else:
            typer.echo(geometry.measure(cloud, kind).model_dump_json(indent=2))


@app.command(rich_help_panel="Author and validate USD")
def pack(
    usd: Path,
    output: Path,
    physics: Path | None = typer.Option(None, help=_PHYSICS_HELP),
) -> None:
    """Pack one portable USDZ for direct use in OpenUSD and Sim2."""
    with _errors():
        package = import_module("dimos.real2sim.scenes.package")
        typer.echo(json.dumps(package.pack_scene(usd, output, physics=physics), indent=2))


@app.command(rich_help_panel="Camera and recording tools")
def inspect_walk(
    recording: Path,
    prefix: str = "",
    odometry_stream: str = "odometry",
    max_gap_s: float | None = None,
) -> None:
    """Report LiDAR, IMU, sensor pose and map coverage in a closed DimOS recording."""
    with _errors():
        capture = import_module("dimos.real2sim.survey.capture")
        report = capture.inspect_walk(
            recording, prefix=prefix, odometry_stream=odometry_stream, max_gap_s=max_gap_s
        )
        typer.echo(report.model_dump_json(indent=2))


@app.command(rich_help_panel="Camera and recording tools")
def register(
    clip: Path,
    folder: Path,
    hz: float = 3.0,
    max_size: int = 1600,
    threads: int = 4,
    revisits: int = typer.Option(0, min=0, max=32),
    exclude: Path | None = None,
    refine: Path | None = typer.Option(
        None, help="JSON array of inclusive fit frame ranges to sample more densely."
    ),
    subdivisions: int = typer.Option(
        2, min=2, help="Subdivide each --hz bin inside --refine ranges. Keeps the base sample."
    ),
    calibration: Path | None = typer.Option(
        None, help="Read the fixed lens from a calibration file."
    ),
) -> None:
    """Extract fit frames and recover cameras. Exclude inclusive index pairs before selection."""
    with _errors():
        if folder.exists():
            raise ValueError("Choose a fresh capture directory")
        video = import_module("dimos.real2sim.survey.video")
        plan = _calibration(calibration)
        video.extract_views(
            clip,
            folder,
            hz=hz,
            max_size=max_size,
            exclude=_intervals(exclude),
            refine=_intervals(refine),
            subdivisions=subdivisions,
            intrinsics=plan.intrinsics if plan else None,
        )
        model = video.reconstruct(folder, threads=threads, revisits=revisits)
        typer.echo(
            json.dumps(
                {
                    "registered": len(model.views),
                    "selected": model.total_views,
                    "rms_px": model.rms_point_error_px,
                    "units": "relative",
                    "fit_review": video.fit_review_summary(folder / "fit-review.json"),
                }
            )
        )


@app.command(rich_help_panel="Camera and recording tools")
def review_fit(capture: Path, output: Path) -> None:
    """Inspect an existing sparse reconstruction without rerunning registration."""
    with _errors():
        video = import_module("dimos.real2sim.survey.video")
        planes = import_module("dimos.real2sim.survey.planes")
        model = planes.cameras(capture)
        clip = video.Clip.model_validate_json((capture / "clip.json").read_bytes())
        scene = planes.sparse_model(capture, model)
        report = video.fit_review(clip, scene)
        with output.open("x") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
        typer.echo(json.dumps(video.fit_review_summary(output), indent=2))


@app.command(rich_help_panel="Camera and recording tools")
def recover(
    capture: Path, output: Path, threads: int = 4, window: int = 86, stride: int = 5
) -> None:
    """Retry missed views using saved features. Keep the original, rerun calibration."""
    with _errors():
        video = import_module("dimos.real2sim.survey.video")
        model = video.recover(capture, output, threads=threads, window=window, stride=stride)
        typer.echo(
            json.dumps(
                {
                    "registered": len(model.views),
                    "selected": model.total_views,
                    "rms_px": model.rms_point_error_px,
                    "units": "relative",
                    "fit_review": video.fit_review_summary(output / "fit-review.json"),
                }
            )
        )


@app.command(rich_help_panel="Camera and recording tools")
def calibrate(capture: Path, anchors: Path, output: Path) -> None:
    """Fit a horizontal square marker frame. Write metric views and withheld length error."""
    with _errors():
        solver = import_module("dimos.real2sim.survey.calibration")
        photos = solver.calibrate(capture, solver.Anchors.model_validate_json(anchors.read_bytes()))
        with output.open("x") as stream:
            stream.write(photos.model_dump_json(indent=2) + "\n")
        frame = photos.frame
        typer.echo(
            json.dumps(
                {
                    "path": str(output),
                    "scale": frame.scale,
                    "check_error_m": frame.check_error_m,
                    "detections": {k: len(v.observations) for k, v in frame.markers.items()},
                }
            )
        )


@app.command(rich_help_panel="Author and validate USD")
def probe(usd: Path, plan: Path, output: Path) -> None:
    """Check a collision sweep and released support. Exit 1 for failed or unknown."""
    with _errors():
        result = import_module("dimos.real2sim.scenes.passage").probe_file(usd, plan, output)
        typer.echo(result.model_dump_json())
        if result.status != "passed":
            raise typer.Exit(1)


@app.command(rich_help_panel="Author and validate USD")
def compare(
    folder: Path,
    calibration: Path,
    usd: Path,
    output: Path,
    check: bool = False,
    also: list[Path] | None = typer.Option(
        None,
        help="Render additional USD revisions side by side with these same cameras. Repeatable.",
    ),
    stereo: bool = typer.Option(False, help="Estimate axial depth from other fit images."),
    depth_set: Path | None = typer.Option(
        None, help="Registered depth manifest (references.json)."
    ),
    lidar: Path | None = typer.Option(
        None, help="Registered metric returns, e.g. survey/points.npy."
    ),
    visibility: tuple[int, float] | None = typer.Option(
        None,
        help="For multi-view LiDAR, mask likely occlusions within this pixel radius and above this depth step (m). Retain raw statistics.",
    ),
    supports: Path | None = typer.Option(
        None, help="Object prim to expected support prim, or null for no support claim."
    ),
    tolerance_m: float = typer.Option(
        0.05, help="Highlight signed depth disagreements beyond this distance."
    ),
) -> None:
    """Compare Sim2 camera RGB against metric photo poses. Reserve --check for final review."""
    with _errors():
        photometry = import_module("dimos.real2sim.scenes.photometry")
        scenes = [usd, *(also or [])]
        if also:
            output.mkdir(parents=True, exist_ok=False)
        reports = [
            photometry.compare_photos(
                folder,
                calibration,
                scene,
                output / str(i) if also else output,
                check=check,
                stereo=stereo,
                depth_set=depth_set,
                lidar=lidar,
                visibility=visibility,
                supports=supports,
                tolerance_m=tolerance_m,
            )
            for i, scene in enumerate(scenes)
        ]
        result = photometry.compare_revisions(output, scenes, reports) if also else reports[0]
        typer.echo(json.dumps(result))


@app.command(rich_help_panel="Author and validate USD")
def bake(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Bake rectified surface materials and evidence masks from visible fit views."""
    with _errors():
        photometry = import_module("dimos.real2sim.scenes.photometry")
        result = photometry.bake_surfaces(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result))


@app.command(rich_help_panel="Author and validate USD")
def relight(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Fit grouped USD light exposure and select the best actual Sim2 rerender."""
    with _errors():
        photometry = import_module("dimos.real2sim.scenes.photometry")
        result = photometry.fit_lighting(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result["selected"]))


@app.command("fit-pose", rich_help_panel="Author and validate USD")
def fit_pose(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Propose an XY and yaw correction from tracked object landmarks on fit images."""
    with _errors():
        solver = import_module("dimos.real2sim.scenes.pose_fit")
        result = solver.propose_pose(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result))


@app.command(name="workspace", rich_help_panel="Authoring and review")
def workspace_command(
    survey: Path,
    output: Path,
    capture: Path | None = None,
    views: int | None = typer.Option(None, min=1),
) -> None:
    """Start an editable workspace. --views sets the number of evenly sampled fit views per review."""
    with _errors():
        api = import_module("dimos.real2sim.scenes.workspace")
        settings = api.start_workspace(survey, output, capture=capture, views=views)
        typer.echo(settings.model_dump_json(indent=2))


@app.command(rich_help_panel="Authoring and review")
def tools(workspace: Path | None = None) -> None:
    """Discover installed helpers and, optionally, a project's tools/*.py without executing them."""
    with _errors():
        library = import_module("dimos.real2sim.scenes.author_tools")
        typer.echo(json.dumps(library.list_tools(workspace), indent=2))


def _summary(record: dict[str, Any]) -> None:
    typer.echo(
        json.dumps(
            {
                key: record[key]
                for key in (
                    "name",
                    "scene_revision",
                    "physics_sha256",
                    "missing",
                    "unexplained_regions",
                    "mean_rgb_mae",
                    "probes",
                    "delta",
                )
                if key in record
            },
            indent=2,
        )
    )


@app.command(rich_help_panel="Authoring and review")
def review(
    workspace: Path,
    name: str,
    parent: str | None = None,
    physics: Path | None = typer.Option(None, help=_PHYSICS_HELP),
) -> None:
    """Freeze scene.usda, reconcile the source inventory and rerun matched views and physical probes."""
    with _errors():
        api = import_module("dimos.real2sim.scenes.workspace")
        _summary(api.review_workspace(workspace, name, parent=parent, physics=physics))


@app.command(rich_help_panel="Authoring and review")
def audit(workspace: Path, name: str, video: Path, output: Path) -> None:
    """Audit the selected frozen USDZ on excluded video intervals after fitting has ended."""
    with _errors():
        api = import_module("dimos.real2sim.scenes.workspace")
        result = api.audit_workspace(workspace, name, video, output)
        typer.echo(json.dumps(result, indent=2))


@app.command(name="run", rich_help_panel="Authoring and review")
def agent_run(
    workspace: Path,
    task: str = typer.Option(..., help="Workspace and interaction to model."),
    physics: Path | None = typer.Option(None, help=_PHYSICS_HELP),
) -> None:
    """Run author and independent reviewer in fresh DimOS agent conversations. Uses the configured model."""
    with _errors():
        api = import_module("dimos.real2sim.scenes.workspace")
        api.Workspace.load(workspace)
        brief = workspace / "brief.txt"
        if brief.exists():
            if brief.read_text().strip() != task.strip():
                raise ValueError("Use a new workspace for a different brief")
        else:
            brief.write_text(task + "\n")
        for skill, name, parent in (
            ("real2sim", "initial", None),
            ("real2sim-review", "refined", "initial"),
        ):
            saved = workspace / "reviews" / name / "review.json"
            if saved.exists():
                record = json.loads(saved.read_bytes())
                if record.get("physics_sha256") != (api.sha256(physics) if physics else None):
                    raise ValueError(f"{name} used different physics. Use review with a new name.")
                _summary(record)
                continue
            prompt = f"/skill:{skill} Work in the current workspace. Read brief.txt. The host will freeze and measure {name} after you return."
            subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.entry",
                    "agent",
                    "run",
                    "--profile",
                    "general",
                    "--cwd",
                    str(workspace.resolve()),
                    prompt,
                ],
                check=True,
            )
            _summary(api.review_workspace(workspace, name, parent=parent, physics=physics))
