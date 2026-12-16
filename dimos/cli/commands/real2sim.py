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


"""Local reconstruction commands. Keep COLMAP, USD and MuJoCo optional at CLI startup."""

from collections.abc import Iterator
from contextlib import contextmanager
from importlib import import_module
import json
from pathlib import Path

from pydantic import TypeAdapter
import typer

real2sim_app = typer.Typer(
    help="Inspect a recorded survey or prepare a Sim2 scene from a walkthrough.", no_args_is_help=True
)


@contextmanager
def _errors() -> Iterator[None]:
    try:
        yield
    except ImportError as exc:
        if exc.name and exc.name.split(".")[0] == "aha3d":
            raise typer.BadParameter(
                "Install the offline helpers from dimos/perception/survey/requirements-appearance.txt"
            ) from exc
        raise typer.BadParameter(f"Use Python 3.12 with dimos[real2sim]. {exc}") from exc
    except (ValueError, OSError) as exc:
        raise typer.BadParameter(str(exc)) from exc


@real2sim_app.command()
def guide() -> None:
    """Print the same installed reconstruction instructions the DimOS agent uses."""
    typer.echo(
        (
            Path(__file__).resolve().parents[2] / "agents/harness/skills/real2sim/SKILL.md"
        ).read_text()
    )


@real2sim_app.command()
def inspect_walk(
    recording: Path,
    prefix: str = "",
    odometry_stream: str = "odometry",
    max_gap_s: float | None = None,
) -> None:
    """Report LiDAR, IMU, sensor pose and map coverage in a closed DimOS recording."""
    with _errors():
        capture = import_module("dimos.perception.survey.capture")
        report = capture.inspect_walk(
            recording, prefix=prefix, odometry_stream=odometry_stream, max_gap_s=max_gap_s
        )
        typer.echo(report.model_dump_json(indent=2))


@real2sim_app.command()
def register(
    clip: Path,
    folder: Path,
    hz: float = 3.0,
    max_size: int = 1600,
    threads: int = 4,
    revisits: int = typer.Option(0, min=0, max=32),
    exclude: Path | None = None,
) -> None:
    """Extract fit frames and recover cameras. Exclude inclusive index pairs before selection."""
    with _errors():
        if folder.exists():
            raise ValueError("Choose a fresh capture directory")
        video = import_module("dimos.perception.survey.video")
        intervals = (
            TypeAdapter(tuple[tuple[int, int], ...]).validate_json(
                exclude.read_bytes(), strict=True
            )
            if exclude
            else ()
        )
        video.extract_views(clip, folder, hz=hz, max_size=max_size, exclude=intervals)
        model = video.reconstruct(folder, threads=threads, revisits=revisits)
        typer.echo(
            json.dumps(
                {
                    "registered": len(model.views),
                    "selected": model.total_views,
                    "rms_px": model.rms_point_error_px,
                    "units": "relative",
                }
            )
        )


@real2sim_app.command()
def recover(
    capture: Path, output: Path, threads: int = 4, window: int = 86, stride: int = 5
) -> None:
    """Retry missed views using saved features. Keep the original, rerun calibration."""
    with _errors():
        model = import_module("dimos.perception.survey.video").recover(
            capture, output, threads=threads, window=window, stride=stride
        )
        typer.echo(
            json.dumps(
                {
                    "registered": len(model.views),
                    "selected": model.total_views,
                    "rms_px": model.rms_point_error_px,
                    "units": "relative",
                }
            )
        )


@real2sim_app.command()
def calibrate(capture: Path, anchors: Path, output: Path) -> None:
    """Fit a horizontal square marker frame. Write metric views and withheld length error."""
    with _errors():
        solver = import_module("dimos.perception.survey.calibration")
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


@real2sim_app.command()
def probe(usd: Path, plan: Path, output: Path) -> None:
    """Check a collision sweep and released support. Exit 1 for failed or unknown."""
    with _errors():
        result = import_module("dimos.simulation.scenes.passage").probe_file(usd, plan, output)
        typer.echo(result.model_dump_json())
        if result.status != "passed":
            raise typer.Exit(1)


@real2sim_app.command()
def draft(
    clip: Path, folder: Path, hz: float = 3.0, max_size: int = 1600, threads: int = 4
) -> None:
    """Extract frames, recover cameras and propose unscaled surfaces in a fresh directory."""
    with _errors():
        if folder.exists():
            raise ValueError(
                f"{folder} already exists. Keep earlier attempts in separate directories"
            )
        video = import_module("dimos.perception.survey.video")
        planes = import_module("dimos.perception.survey.planes")
        video.extract_views(clip, folder, hz=hz, max_size=max_size)
        model = video.reconstruct(folder, threads=threads)
        result = planes.prepare(folder)
        typer.echo(
            json.dumps(
                {
                    "units": "relative",
                    "registered": len(model.views),
                    "total": model.total_views,
                    "patches": list(result.patches),
                    "unassigned_tracks": result.unassigned,
                    "reserved": result.check_images,
                    "review": str(folder / "overlays"),
                }
            )
        )


@real2sim_app.command()
def refine(folder: Path, edits: Path, output: Path) -> None:
    """Refit edited training tracks and draw overlays. No measured distance required."""
    with _errors():
        room = import_module("dimos.perception.survey.room")
        errors = room.refine_room(folder, edits, output)
        typer.echo(json.dumps({"fit_errors_px": errors, "review": str(output / "fit.json")}))
        if not errors:
            raise ValueError(f"No usable tops. Inspect {output / 'fit.json'} for rejected tracks")


@real2sim_app.command("export")
def export_scene(folder: Path, plan: Path, output: Path) -> None:
    """Check independent measurements and publish an inspected USD revision."""
    with _errors():
        room = import_module("dimos.perception.survey.room")
        survey = import_module("dimos.simulation.scenes.survey")
        binding = room.RoomPlan.model_validate_json(plan.read_bytes())
        fitted = room.fit_room(folder, binding, output)
        report = survey.export_room(fitted, output)
        typer.echo(
            json.dumps(
                {
                    "revision": room.sha256(output / "report.json"),
                    "scene": str(output / "scene.usda"),
                    "settling_drift_m": report["settling_drift_m"],
                }
            )
        )


@real2sim_app.command()
def verify(
    output: Path,
    revision: str,
    g1: bool = typer.Option(
        False, "--g1", help="Also fit the simulated G1 with hands and sensors at spawn."
    ),
) -> None:
    """Check a pinned revision, recompile the sensor and physics scenes and retest gravity."""
    with _errors():
        room = import_module("dimos.perception.survey.room")
        survey = import_module("dimos.simulation.scenes.survey")
        config = import_module("dimos.simulation.scenes.surveyed_room").load_room(output, revision)
        fitted = room.Room.model_validate_json((output / "room.json").read_bytes())
        boxes = survey.geometry(fitted)
        survey.clearances(fitted, boxes)
        checks = survey.inspect(output / "scene.usda", fitted, boxes)
        if g1:
            try:
                plant = import_module("dimos.evals.environments.lib.g1_plant")
            except ImportError as exc:
                raise ValueError(
                    f"The optional G1 check also needs dimos[g1-holosoma]. {exc}"
                ) from exc
            checks["g1_spawn"] = plant.check_surveyed_spawn(
                config, fitted.plan.approach_xy_m[0], fitted.plan.envelope_m
            )
        typer.echo(json.dumps({"revision": revision, **checks}))


@real2sim_app.command()
def compare(
    folder: Path,
    calibration: Path,
    usd: Path,
    output: Path,
    check: bool = False,
    stereo: bool = typer.Option(False, help="Estimate axial depth from other fit images."),
    depth_set: Path | None = typer.Option(
        None, help="Registered depth manifest (references.json)."
    ),
    tolerance_m: float = typer.Option(
        0.05, help="Highlight signed depth disagreements beyond this distance."
    ),
) -> None:
    """Compare Sim2 camera RGB against metric photo poses. Reserve --check for final review."""
    with _errors():
        photometry = import_module("dimos.simulation.scenes.photometry")
        result = photometry.compare_photos(
            folder,
            calibration,
            usd,
            output,
            check=check,
            stereo=stereo,
            depth_set=depth_set,
            tolerance_m=tolerance_m,
        )
        typer.echo(json.dumps(result))


@real2sim_app.command()
def bake(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Rectify photo materials from fit views, with AHa-3D installed for offline authoring."""
    with _errors():
        photometry = import_module("dimos.simulation.scenes.photometry")
        result = photometry.bake_surfaces(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result))


@real2sim_app.command()
def relight(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Fit grouped USD light exposure and select the best actual Sim2 rerender."""
    with _errors():
        photometry = import_module("dimos.simulation.scenes.photometry")
        result = photometry.fit_lighting(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result["selected"]))


@real2sim_app.command("fit-pose")
def fit_pose(folder: Path, calibration: Path, usd: Path, plan: Path, output: Path) -> None:
    """Propose an XY and yaw correction from tracked object landmarks on fit images."""
    with _errors():
        solver = import_module("dimos.simulation.scenes.pose_fit")
        result = solver.propose_pose(folder, calibration, usd, plan, output)
        typer.echo(json.dumps(result))
