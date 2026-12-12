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

"""Qualify upstream interaction retargeting on an exported G1/Dex/tote plant.

Run with the pinned holosoma-retargeting environment. Inputs are an unmodified
sim2 MJCF export, a measured carrying state, and an upstream dense carry motion.
Only the optimization model freezes unrelated objects and adds massless marker
frames. Physics evaluation must use the original apartment plant.

This is an offline reference-generation experiment, not a task execution owner.
The upstream optimizer retains foot sticking, joint limits and nonpenetration.
Grasp markers derive from the measured rigid object-to-wrist transforms. They
are desired geometric constraints; only a loaded physical rollout establishes
whether the grasp survives.
"""

import argparse
import hashlib
from importlib.metadata import distribution
from itertools import product
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any
import xml.etree.ElementTree as ET
import zipfile

from holosoma_retargeting.config_types.retargeter import FootLockConfig
from holosoma_retargeting.src.interaction_mesh_retargeter import InteractionMeshRetargeter
import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation, Slerp

ROBOT = "main/pelvis"
OBJECT = "/apartment/tote_sand"
WRISTS = ("left_wrist_yaw_link", "right_wrist_yaw_link")
BODY_PRIOR = (
    "pelvis",
    "torso_link",
    "left_hip_pitch_link",
    "left_knee_link",
    "left_ankle_roll_link",
    "right_hip_pitch_link",
    "right_knee_link",
    "right_ankle_roll_link",
    "left_shoulder_pitch_link",
    "left_elbow_link",
    "right_shoulder_pitch_link",
    "right_elbow_link",
)
GRASP_MARKERS = np.array([[0, 0, 0], [0.08, 0, 0], [0, 0.06, 0]])


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def optimization_model(
    plant: Path, state: dict[str, NDArray[Any]], directory: Path
) -> tuple[Path, dict[str, NDArray[np.float64]]]:
    """Preserve real geometry; reorder robot/object roots for upstream's ABI."""
    with zipfile.ZipFile(plant) as archive:
        xml_names = [name for name in archive.namelist() if name.endswith(".xml")]
        if len(xml_names) != 1:
            raise ValueError("Expected one self-contained sim2 MJCF export")
        tree = ET.fromstring(archive.read(xml_names[0]))
    world = tree.find("worldbody")
    assert world is not None
    body_states = {
        str(name): (position, quaternion)
        for name, position, quaternion in zip(
            state["body_names"], state["body_pos"], state["body_quat"], strict=True
        )
    }
    robot = next(body for body in world.findall("body") if body.get("name") == ROBOT)
    tote = next(body for body in world.findall("body") if body.get("name") == OBJECT)
    for body in world.findall("body"):
        if body is robot or body is tote:
            continue
        for joint in list(body.findall("joint")):
            if joint.get("type") == "free":
                body.remove(joint)
                position, quaternion = body_states[body.get("name", "")]
                body.set("pos", " ".join(map(str, position)))
                body.set("quat", " ".join(map(str, quaternion)))
    world.remove(robot)
    world.remove(tote)
    world.insert(0, robot)
    world.append(tote)
    # Upstream identifies environment collision pairs by the ground name.
    for geom in world.findall("geom"):
        if geom.get("contype", "1") != "0" or geom.get("conaffinity", "1") != "0":
            geom.set("name", "ground/" + geom.get("name", "unnamed"))
    for key in ("keyframe", "sensor"):
        element = tree.find(key)
        if element is not None:
            tree.remove(element)
    # sim2's compiled export retains rendering UV arrays without the original
    # face-UV indices. They cannot round-trip through MuJoCo's XML compiler.
    # The optimizer needs collision geometry only; UVs never affect that shape.
    for parent in tree.iter():
        for geom in list(parent.findall("geom")):
            if geom.get("contype", "1") == "0" and geom.get("conaffinity", "1") == "0":
                parent.remove(geom)
            else:
                geom.attrib.pop("material", None)
    asset = tree.find("asset")
    assert asset is not None
    used_meshes = {geom.get("mesh") for geom in tree.iter("geom")}
    for child in list(asset):
        if child.tag != "mesh" or child.get("name") not in used_meshes:
            asset.remove(child)
        else:
            child.attrib.pop("texcoord", None)
            child.attrib.pop("facetexcoord", None)
    markers: dict[str, NDArray[np.float64]] = {}
    for body in robot.iter("body"):
        name = body.get("name", "")
        if name in [f"main/{wrist}" for wrist in WRISTS]:
            for index, offset in enumerate(GRASP_MARKERS):
                marker = f"{name}/grasp_{index}"
                ET.SubElement(body, "body", name=marker, pos=" ".join(map(str, offset)))
                markers[marker] = offset.copy()
        if name.endswith("ankle_roll_link"):
            spheres = [g for g in body.findall("geom") if g.get("type", "sphere") == "sphere"]
            if len(spheres) != 4:
                raise ValueError(f"Expected four actual foot contact spheres on {name}")
            for index, geom in enumerate(spheres):
                marker = f"{name}/contact_{index}"
                offset = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
                ET.SubElement(body, "body", name=marker, pos=geom.get("pos", "0 0 0"))
                markers[marker] = offset
    path = directory / "robot_w_tote_sand.xml"
    ET.ElementTree(tree).write(path)
    return path, markers


def measured_qpos(model: mujoco.MjModel, state: dict[str, NDArray[Any]]) -> NDArray[np.float64]:
    """Map by joint/body name; never assume the apartment's qpos ordering."""
    q = model.qpos0.copy()
    joints = {
        str(name): float(state["qpos"][address])
        for name, kind, address in zip(
            state["joint_names"], state["joint_types"], state["joint_qposadr"], strict=True
        )
        if int(kind) in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
    }
    bodies = state["body_names"].tolist()
    for index in range(model.njnt):
        joint = model.joint(index)
        address = int(model.jnt_qposadr[index])
        if model.jnt_type[index] == mujoco.mjtJoint.mjJNT_FREE:
            body = bodies.index(model.body(model.jnt_bodyid[index]).name)
            q[address : address + 7] = np.r_[state["body_pos"][body], state["body_quat"][body]]
        else:
            q[address] = joints[joint.name]
    return q


def generate(args: argparse.Namespace) -> None:
    generator_source = Path(__file__).read_bytes()
    with np.load(args.state) as archive:
        state = dict(archive)
    with np.load(args.motion) as archive:
        source = dict(archive)
    fps = float(source["fps"].reshape(-1)[0])
    if not np.isfinite(fps) or fps <= 0:
        raise ValueError("Source motion must declare a finite positive frame rate")
    if not 0 <= args.start < args.end < len(source["body_pos_w"]):
        raise ValueError("Source frame range must contain at least two recorded frames")
    if not np.isfinite(args.prepare_seconds) or not 0 <= args.prepare_seconds <= 5:
        raise ValueError("Preparation must be between zero and five seconds")
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "generator.py").write_bytes(generator_source)
    model_path, markers = optimization_model(args.plant, state, args.output)
    model = mujoco.MjModel.from_xml_path(str(model_path))
    q_initial = measured_qpos(model, state)
    if model.nq != 47 or model.nv != 45:
        raise ValueError("Expected the actual 33-joint robot and exactly two free roots")
    data = mujoco.MjData(model)
    data.qpos[:] = q_initial
    mujoco.mj_forward(model, data)
    # Verify body transforms survived reordering and freezing unrelated roots.
    errors, orientation_errors = [], []
    for name in (ROBOT, OBJECT, *(f"main/{w}" for w in WRISTS)):
        index = state["body_names"].tolist().index(name)
        errors.append(float(np.linalg.norm(data.body(name).xpos - state["body_pos"][index])))
        orientation_errors.append(
            float(
                (
                    Rotation.from_quat(data.body(name).xquat, scalar_first=True)
                    * Rotation.from_quat(state["body_quat"][index], scalar_first=True).inv()
                ).magnitude()
            )
        )
    if max(errors) > 1e-6 or max(orientation_errors) > 1e-6:
        raise ValueError("Optimization export changed physical body frames")

    source_names = source["body_names"].tolist()
    pelvis_index = source_names.index("pelvis")
    frames = np.arange(args.start, args.end + 1)
    positions = source["body_pos_w"][frames]
    rotations = source["body_quat_w"][frames]
    yaw = Rotation.from_quat(data.body(ROBOT).xquat, scalar_first=True).as_euler("xyz")[2]
    source_yaw = Rotation.from_quat(rotations[0, pelvis_index], scalar_first=True).as_euler("xyz")[
        2
    ]
    alignment = Rotation.from_euler("z", yaw - source_yaw)
    translation = data.body(ROBOT).xpos - alignment.apply(positions[0, pelvis_index])
    translation[2] = 0  # Preserve source foot clearance relative to the real floor.
    object_initial = data.body(OBJECT).xpos.copy()
    object_rotation = Rotation.from_quat(data.body(OBJECT).xquat, scalar_first=True)
    source_object_rotation = Rotation.from_quat(source["object_quat_w"][frames], scalar_first=True)
    object_rotations = (
        alignment
        * source_object_rotation
        * source_object_rotation[0].inv()
        * alignment.inv()
        * object_rotation
    )
    object_positions = object_initial + alignment.apply(
        source["object_pos_w"][frames] - source["object_pos_w"][frames[0]]
    )
    # Optional bounded aisle-to-counter path augmentation. Preserve the source
    # articulated gait about its pelvis while placing that gait along a smooth
    # curve. The optimizer still owns contact, joint and collision constraints.
    path_roots = None
    path_rotations = None
    if args.root_goal is not None:
        end = np.asarray(args.root_goal[:2], dtype=float)
        start = data.body(ROBOT).xpos[:2].copy()
        distance = np.linalg.norm(end - start)
        if not np.isfinite(args.root_goal).all() or not 0.1 <= distance <= 2.0:
            raise ValueError("Root path goal must be finite and between 10 cm and 2 m away")
        controls = np.array(
            [
                start,
                start + distance / 3 * np.array([np.cos(yaw), np.sin(yaw)]),
                end
                - distance / 3 * np.array([np.cos(args.root_goal[2]), np.sin(args.root_goal[2])]),
                end,
            ]
        )
        travel = np.r_[
            0, np.cumsum(np.linalg.norm(np.diff(positions[:, pelvis_index, :2], axis=0), axis=1))
        ]
        if travel[-1] <= 1e-6:
            raise ValueError("Path augmentation requires a moving source gait")
        s = (travel / travel[-1])[:, None]
        xy = (
            (1 - s) ** 3 * controls[0]
            + 3 * (1 - s) ** 2 * s * controls[1]
            + 3 * (1 - s) * s**2 * controls[2]
            + s**3 * controls[3]
        )
        # A short curve's tangent can demand a large yaw jump at first motion.
        # Give heading its own zero-rate endpoint profile, rather than snapping
        # the loaded object to that tangent. Lateral gait remains explicit in
        # the transformed whole-body reference and must be checked in dynamics.
        angle = np.arctan2(np.sin(args.root_goal[2] - yaw), np.cos(args.root_goal[2] - yaw))
        phase = s[:, 0]
        heading = yaw + angle * phase**3 * (10 - 15 * phase + 6 * phase**2)
        source_heading = Rotation.from_quat(rotations[:, pelvis_index], scalar_first=True).as_euler(
            "xyz"
        )[:, 2]
        path_rotations = Rotation.from_euler("z", (heading - source_heading)[:, None])
        path_roots = np.c_[xy, positions[:, pelvis_index, 2]]
        relative_object = object_initial - data.body(ROBOT).xpos
        turns = Rotation.from_euler("z", (heading - yaw)[:, None])
        object_positions = np.c_[xy, np.full(len(frames), data.body(ROBOT).xpos[2])] + turns.apply(
            np.tile(relative_object, (len(frames), 1))
        )
        object_rotations = turns * object_rotation
    if args.hold_carry_height:
        object_positions[:, 2] = object_initial[2]
        if path_rotations is None:
            relative = source_object_rotation * source_object_rotation[0].inv()
            forward = relative.apply(np.tile([1.0, 0.0, 0.0], (len(frames), 1)))
            turns = Rotation.from_euler(
                "z", np.unwrap(np.arctan2(forward[:, 1], forward[:, 0]))[:, None]
            )
            object_rotations = alignment * turns * alignment.inv() * object_rotation
    if args.carry_height is not None:
        if not object_initial[2] <= args.carry_height <= object_initial[2] + 0.35:
            raise ValueError("Carry height must rise by at most 35 cm from the measured grasp")
        object_positions[:, 2] = args.carry_height

    def body_points(points: NDArray[np.float64]) -> NDArray[np.float64]:
        if path_roots is not None and path_rotations is not None:
            return np.asarray(
                path_roots + path_rotations.apply(points - positions[:, pelvis_index]),
                dtype=np.float64,
            )
        return np.asarray(alignment.apply(points) + translation, dtype=np.float64)

    mapping = {name: f"main/{name}" for name in BODY_PRIOR}
    mapping.update({name: name for name in markers})
    targets = []
    for name, body in mapping.items():
        if "/grasp_" in name:
            local = object_rotation.inv().apply(data.body(body).xpos - object_initial)
            targets.append(
                object_positions + object_rotations.apply(np.tile(local, (len(frames), 1)))
            )
        elif "/contact_" in name:
            parent = name.split("/contact_")[0].removeprefix("main/")
            index = source_names.index(parent)
            local = markers[name]
            points = positions[:, index] + Rotation.from_quat(
                rotations[:, index], scalar_first=True
            ).apply(np.tile(local, (len(frames), 1)))
            targets.append(body_points(points))
        else:
            targets.append(body_points(positions[:, source_names.index(name)]))
    targets_array = np.stack(targets, axis=1)
    # Short stationary preparation connects the measured grasp to the source
    # stance. Both feet stay fixed until the source gait starts.
    lead = round(args.prepare_seconds * fps)
    initial_points = np.stack([data.body(body).xpos.copy() for body in mapping.values()])
    phase = np.linspace(0, 1, lead, endpoint=False)
    blend = phase**3 * (10 - 15 * phase + 6 * phase**2)
    prepared = (
        initial_points[None] + blend[:, None, None] * (targets_array[0] - initial_points)[None]
    )
    targets_array = np.concatenate((prepared, targets_array))
    object_poses = np.c_[object_positions, object_rotations.as_quat(scalar_first=True)]
    prepared_objects = np.repeat(q_initial[None, -7:], lead, axis=0)
    prepared_objects[:, :3] += blend[:, None] * (object_poses[0, :3] - q_initial[-7:-4])
    object_poses = np.concatenate((prepared_objects, object_poses))
    nominal = np.repeat(q_initial[None], len(frames), axis=0)
    nominal[:, :3] = body_points(positions[:, pelvis_index])
    nominal[:, 3:7] = (
        (path_rotations if path_rotations is not None else alignment)
        * Rotation.from_quat(rotations[:, pelvis_index], scalar_first=True)
    ).as_quat(scalar_first=True)
    # The upstream nominal cost uses quaternion coordinates. Preserve one
    # hemisphere across the measured-to-source boundary; q and -q represent
    # the same pose but a sign jump is a large, false optimization error.
    previous_quaternion = q_initial[3:7]
    for frame in nominal:
        if np.dot(previous_quaternion, frame[3:7]) < 0:
            frame[3:7] *= -1
        previous_quaternion = frame[3:7]
    for column, name in enumerate(source["joint_names"]):
        address = int(model.joint(f"main/{name}").qposadr[0])
        nominal[:, address] = source["joint_pos"][frames, 7 + column]
    nominal_preparation = q_initial[None] + blend[:, None] * (nominal[0] - q_initial)[None]
    if lead:
        nominal_preparation[:, 3:7] = Slerp(
            [0, 1],
            Rotation.from_quat(np.stack((q_initial[3:7], nominal[0, 3:7])), scalar_first=True),
        )(blend).as_quat(scalar_first=True)
    nominal = np.concatenate((nominal_preparation, nominal))
    nominal[:, -7:] = object_poses
    # Native frame rates stay explicit. Retargeter's output default is 30 Hz;
    # overwrite it with the source rate without changing the solved samples.
    feet = [name for name in markers if "/contact_" in name]
    sticking = [{"left": True, "right": True} for _ in range(lead)]
    source_feet = [source_names.index(f"{side}_ankle_roll_link") for side in ("left", "right")]
    foot_velocity = np.gradient(positions[:, source_feet], axis=0) * fps
    for index in range(len(frames)):
        sticking.append(
            {
                side: bool(
                    positions[index, source_feet[j], 2] < 0.055
                    and np.linalg.norm(foot_velocity[index, j, :2]) < 0.2
                )
                for j, side in enumerate(("left", "right"))
            }
        )
    if args.solve_substeps > 1:
        # Contact-rich SQP can fail when a moving object crosses a finger in
        # the initial linearization. Use geometric continuation at a finer
        # time grid; do not remove collision constraints or slow the playback.
        times = np.arange(len(targets_array), dtype=float)
        fine = np.arange((len(times) - 1) * args.solve_substeps + 1) / args.solve_substeps

        def interpolate(values: NDArray[np.float64]) -> NDArray[np.float64]:
            flat = values.reshape(len(times), -1)
            return np.stack([np.interp(fine, times, col) for col in flat.T], axis=1).reshape(
                (len(fine), *values.shape[1:])
            )

        targets_array = interpolate(targets_array)
        nominal_quats = Slerp(times, Rotation.from_quat(nominal[:, 3:7], scalar_first=True))(fine)
        object_quats = Slerp(times, Rotation.from_quat(object_poses[:, 3:], scalar_first=True))(
            fine
        )
        nominal = interpolate(nominal)
        nominal[:, 3:7] = nominal_quats.as_quat(scalar_first=True)
        object_poses = interpolate(object_poses)
        object_poses[:, 3:] = object_quats.as_quat(scalar_first=True)
        nominal[:, -7:] = object_poses
        sticking = [sticking[int(np.ceil(t))] for t in fine]
        for column, (name, body) in enumerate(mapping.items()):
            if "/grasp_" in name:
                local = object_rotation.inv().apply(data.body(body).xpos - object_initial)
                targets_array[:, column] = object_poses[:, :3] + object_quats.apply(
                    np.tile(local, (len(fine), 1))
                )
    limits_lo, limits_hi = {}, {}
    for index in range(model.njnt):
        if int(model.jnt_type[index]) in (
            int(mujoco.mjtJoint.mjJNT_HINGE),
            int(mujoco.mjtJoint.mjJNT_SLIDE),
        ):
            address = int(model.jnt_qposadr[index])
            if "/finger_" in model.joint(index).name:
                limits_lo[str(address)] = float(q_initial[address])
                limits_hi[str(address)] = float(q_initial[address])
    constants = SimpleNamespace(
        ROBOT_URDF_FILE=str(args.output / "robot.urdf"),
        OBJECT_NAME="tote_sand",
        ROBOT_DOF=33,
        DEMO_JOINTS=list(mapping),
        JOINTS_MAPPING=mapping,
        FOOT_STICKING_LINKS=feet,
        MANUAL_LB=limits_lo,
        MANUAL_UB=limits_hi,
        MANUAL_COST={},
        NOMINAL_TRACKING_INDICES=[
            *range(7),
            *(
                int(model.jnt_qposadr[i])
                for i in range(model.njnt)
                if any(part in model.joint(i).name for part in ("hip_", "knee_", "ankle_"))
            ),
        ]
        if args.nominal_gait
        else [],
    )
    kwargs = {}
    if args.grasp_tolerance is not None:
        kwargs["position_tolerances"] = {
            name: args.grasp_tolerance for name in markers if "/grasp_" in name
        }
    if args.lock_support_height:
        kwargs["foot_lock"] = FootLockConfig(
            enable=True,
            windows={
                side: [(i, i) for i, row in enumerate(sticking) if row[side]]
                for side in ("left", "right")
            },
            z_floor=0.005,  # actual foot collision-sphere radius above apartment floor
            tolerance=0.005,
        )
    retargeter = InteractionMeshRetargeter(
        constants,
        None,
        visualize=False,
        debug=False,
        foot_sticking_tolerance=0.001 / args.solve_substeps,
        **kwargs,
    )
    # Collision-surface samples come from the actual tote meshes in the plant.
    tote_id = model.body(OBJECT).id
    points = []
    for index in range(model.ngeom):
        if model.geom_bodyid[index] != tote_id or not (
            model.geom_contype[index] or model.geom_conaffinity[index]
        ):
            continue
        if model.geom_type[index] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = int(model.geom_dataid[index])
            first, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            vertices = model.mesh_vert[first : first + count]
        elif model.geom_type[index] == mujoco.mjtGeom.mjGEOM_BOX:
            vertices = np.array(list(product((-1, 1), repeat=3))) * model.geom_size[index]
        else:
            raise ValueError("Unsupported tote collision shape")
        world_points = vertices @ data.geom_xmat[index].reshape(3, 3).T + data.geom_xpos[index]
        points.extend(object_rotation.inv().apply(world_points - object_initial))
    points_array = np.unique(np.round(np.array(points), 6), axis=0)
    sample = points_array[np.linspace(0, len(points_array) - 1, 100, dtype=int)]
    manifest = {
        "generator_sha256": hashlib.sha256(generator_source).hexdigest(),
        "retargeter_installation": json.loads(
            distribution("holosoma-retargeting").read_text("direct_url.json") or "null"
        ),
        "optimization_export_sha256": sha256(args.plant),
        "state_sha256": sha256(args.state),
        "source_motion_sha256": sha256(args.motion),
        "source_frames": [args.start, args.end],
        "prepare_seconds": args.prepare_seconds,
        "fps": fps,
        "optimization_model": "exact robot/tote geometry; unrelated free objects fixed at measured pose",
        "privileged_inputs": ["measured simulator robot/object pose", "recorded grasp transforms"],
        "frame_roundtrip_error_m": errors,
        "frame_roundtrip_error_rad": orientation_errors,
        "mapping": mapping,
        "grasp_constraint": "three object-relative wrist markers per hand; bounded when tolerance is specified",
        "physical_validation": "required separately on unmodified apartment plant",
        "grasp_position_tolerance_m_per_axis": args.grasp_tolerance,
        "hold_carry_height_and_pitch": args.hold_carry_height,
        "nominal_gait": args.nominal_gait,
        "lock_support_height": args.lock_support_height,
        "root_path_goal_xy_yaw": args.root_goal,
        "root_path_heading": "quintic angle over source arc progress; cubic centreline",
        "carry_height_m": args.carry_height,
        "solver_substeps_per_source_frame": args.solve_substeps,
    }
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    np.savez(
        args.output / "targets.npz",
        positions=targets_array,
        object_poses=object_poses,
        names=list(mapping),
        sticking=np.array([[s["left"], s["right"]] for s in sticking]),
        fps=fps * args.solve_substeps,
        nominal_qpos=nominal,
    )
    result = args.output / "retargeted.npz"
    retargeter.retarget_motion(
        targets_array,
        object_poses,
        object_poses,
        sample,
        sample,
        sticking,
        q_a_init=q_initial[:-7],
        q_nominal_list=nominal if args.nominal_gait else None,
        original=True,
        dest_res_path=str(result),
    )
    with np.load(result) as archive:
        values = dict(archive)
    values["fps"] = np.array(fps * args.solve_substeps)
    values["joint_names"] = np.array(
        [
            model.joint(i).name
            for i in range(model.njnt)
            if model.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE
        ]
    )
    np.savez(result, **values)
    export_reference(
        model,
        values["qpos"][:: args.solve_substeps],
        source["joint_names"].tolist(),
        fps,
        args.output,
    )
    print(
        json.dumps(
            {
                "output": str(result),
                "solver_frames": len(values["qpos"]),
                "solver_fps": fps * args.solve_substeps,
                "reference_frames": len(values["qpos"][:: args.solve_substeps]),
                "reference_fps": fps,
            }
        )
    )


def export_reference(
    model: mujoco.MjModel,
    qpos: NDArray[np.float64],
    joint_names: list[str],
    fps: float,
    output: Path,
) -> None:
    """Export named physical FK in the released tracker reference format."""
    addresses = [int(model.joint(f"main/{name}").qposadr[0]) for name in joint_names]
    body_ids = [index for index in range(model.nbody) if model.body(index).name.startswith("main/")]
    names = [model.body(index).name.removeprefix("main/") for index in body_ids]
    positions, orientations = [], []
    data = mujoco.MjData(model)
    for frame in qpos:
        data.qpos[:] = frame
        mujoco.mj_forward(model, data)
        positions.append(data.xpos[body_ids].copy())
        orientations.append(data.xquat[body_ids].copy())
    joints = qpos[:, addresses]
    velocity = np.zeros_like(joints)
    velocity[:-1] = np.diff(joints, axis=0) * fps
    native = output / "carry.npz"
    np.savez(
        native,
        fps=np.array([fps]),
        joint_names=np.array(joint_names),
        joint_pos=np.c_[qpos[:, :7], joints],
        joint_vel=velocity,
        body_names=np.array(names),
        body_pos_w=np.array(positions),
        body_quat_w=np.array(orientations),
        object_pos_w=qpos[:, -7:-4],
        object_quat_w=qpos[:, -4:],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("plant", "state", "motion", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--start", type=int, default=100)
    parser.add_argument("--end", type=int, default=225)
    parser.add_argument("--prepare-seconds", type=float, default=1.0)
    parser.add_argument("--grasp-tolerance", type=float)
    parser.add_argument("--hold-carry-height", action="store_true")
    parser.add_argument("--nominal-gait", action="store_true")
    parser.add_argument("--lock-support-height", action="store_true")
    parser.add_argument("--root-goal", type=float, nargs=3, metavar=("X", "Y", "YAW"))
    parser.add_argument("--carry-height", type=float)
    parser.add_argument("--solve-substeps", type=int, choices=(1, 2, 4), default=1)
    generate(parser.parse_args())


if __name__ == "__main__":
    main()
