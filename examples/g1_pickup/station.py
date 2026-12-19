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

"""Prepare the SONIC bottle routine on the machine that will run it. Never start devices."""

import argparse
import json
from pathlib import Path
import shutil
from typing import Any

from dimos.autoresearch.artifact import digest
from dimos.orchestration.action_routine import RepeatPrefix, Routine
from dimos.perception.fiducial.registration import Registration
from dimos.robot.unitree.g1.packing import PackingCandidate, PackingSite
from dimos.robot.unitree.g1.packing_artifact import pack_packing_candidate, resolve_scene_model
from dimos.spec.actions import Action


def packing_steps(
    item: str, destination_role: str, bottles: int, *, delivery: bool
) -> list[Action]:
    """Use the same action sequence for the operator and the stepped experiment."""
    steps = [Action(verb="pick", target="bottle"), Action(verb="place", target=item)] * bottles
    if delivery:
        steps.extend(
            [
                Action(verb="pick", target=item),
                Action(verb="carry", target=destination_role),
                Action(verb="place", target=destination_role),
            ]
        )
    return steps


def packing_routine(item: str, goal: str, bottles: int | None, *, delivery: bool) -> Routine:
    """One routine for both the station and the stepped evaluator."""
    if bottles is None and delivery:
        return Routine(
            version=3,
            name="Load and deliver",
            steps=tuple(packing_steps(item, goal, 1, delivery=True)),
            repeat=RepeatPrefix(through=2, while_state="ready"),
        )
    return Routine(
        name="Load and deliver" if delivery else "Bottle to tote",
        steps=tuple(packing_steps(item, goal, bottles or 1, delivery=delivery)),
    )


def prepare(
    inputs: Path,
    destination: Path,
    revision: str,
    lockfile: Path,
    scene: Path | None,
    *,
    bottles: int | None = None,
    wrist: bool = False,
    delivery: bool = False,
) -> Path:
    """Bind the same reviewed bottle program and actor to local dependencies and sensors."""
    source = inputs.resolve(strict=True)
    station = destination.resolve()
    saved = station / "routines"
    saved.mkdir(parents=True, exist_ok=True)
    site_file = source / "site.json"
    site = PackingSite.model_validate_json(site_file.read_bytes())
    survey = source / "survey.npy"
    if digest(survey) != site.survey_sha256:
        raise ValueError("Survey map differs from the selected site")
    actor = (source / "adaptive.onnx").resolve(strict=True)
    sensors: dict[str, Any] = {"site_file": str(site_file), "survey_file": str(survey)}
    config: dict[str, Any] = {}
    if scene is None:
        prefix = ""
        camera = Registration.model_validate_json((source / "head.json").read_bytes())
        sensors["camera"] = camera.model_dump(mode="json")
    else:
        prefix = "main/"
        # SurveyedRoom verifies the revision of the entire USD including referenced assets.
        config["surveyedroom"] = {
            "scene_file": str(scene.resolve()),
            "scene_sha256": site.scene_sha256,
        }
    program = PackingCandidate.model_validate_json((source / "program.json").read_bytes())
    model = resolve_scene_model(source, program.perception_sha256)
    if model is not None:
        sensors["perception_sha256"] = program.perception_sha256
    bundle = station / "candidate.zip"
    pack_packing_candidate(program, bundle, source_revision=revision, lockfile=lockfile)
    # The stepped subject can open the same bundle without the station config.
    if model is not None and station != source:
        shutil.copyfile(model, station / model.name)
    item, destination_role = site.roles.item, site.roles.destination
    routine = packing_routine(
        item, destination_role, bottles if model is not None else bottles or 1, delivery=delivery
    )
    (saved / f"{routine.digest}.json").write_text(
        routine.model_dump_json(indent=2, exclude_none=True) + "\n"
    )
    config[prefix + "contextualskills"] = {"routines": str(saved)}
    config[prefix + "g1packingsensors"] = sensors
    config[prefix + "g1packingskills"] = {
        "site_file": str(site_file),
        "packing_bundle": str(bundle),
        "packing_sha256": digest(bundle),
    }
    config[prefix + "pickupworker"] = {"pickup_onnx": str(actor)}
    if wrist or program.visual_motion is not None:
        config[prefix + "pickupworker"]["wrist_onnx"] = str(
            (source / "wrist.onnx").resolve(strict=True)
        )
    if program.visual_motion is not None:
        config[prefix + "pickupworker"]["motion_onnx"] = str(
            (source / "motion.onnx").resolve(strict=True)
        )
    path = station / ("real.json" if scene is None else "sim.json")
    path.write_text(json.dumps(config, indent=2) + "\n")
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--revision", required=True, help="Installed DimOS source revision")
    parser.add_argument("--lockfile", required=True, type=Path)
    parser.add_argument(
        "--scene", type=Path, help="Prepare Sim2 with this staged USD instead of a physical station"
    )
    parser.add_argument(
        "--wrist", action="store_true", help="Use wrist.onnx with both mounted RGB cameras"
    )
    parser.add_argument(
        "--delivery",
        action="store_true",
        help="Include the loaded carry and set-down for manipulation=full",
    )
    parser.add_argument(
        "--bottles",
        type=int,
        choices=range(1, 7),
        default=None,
        help="Request a fixed number of picks. Learned delivery observes each release by default",
    )
    args = parser.parse_args()
    print(
        prepare(
            args.inputs,
            args.destination,
            args.revision,
            args.lockfile,
            args.scene,
            bottles=args.bottles,
            wrist=args.wrist,
            delivery=args.delivery,
        )
    )


if __name__ == "__main__":
    main()
