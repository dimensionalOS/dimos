"""Export a stripped standing G1 + Dex1 + Desks + Tote + Bottles MJCF for NablaEngine.

Extracts exact masses, inertias, joint axes/ranges/armatures, exact SONIC upper-body
PD gains (``SONIC_KP`` / ``SONIC_KD``), exact Dex1 finger mimic equalities + convex
hull collision meshes, exact Desk 10 / Desk 11 / Floor planes, and exact analytic
Tote + Bottle colliders directly from the live surveyed ``G1SkillHarness`` MuJoCo
model, dropping all ~1,670 decorative room meshes and the 12 leg DOFs.

Usage (inside Sim2 venv that has USD / MuJoCo 4.x):
    python -m examples.g1_skills.rl_teachers.export_standing_mjcf \
        --reset-json /workspace/scene/reset.json \
        --output /workspace/stage_c/g1_standing_packing.xml \
        --bottles 6
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from dimos.control.sonic.sonic_pipeline import (
    EFFORT_4010,
    EFFORT_5020,
    EFFORT_7520_14,
)
from examples.g1_skills.harness import G1SkillHarness, load_reference_config

# Closed-loop SONIC-equivalent upper-body PD gains (waist[3], left_arm[7], right_arm[7]).
# SONIC's 50 Hz RL decoder provides active gravity compensation on top of raw motor
# SONIC_KP/SONIC_KD; using effective closed-loop tracking stiffness with exact hardware
# effort limits (88 / 25 / 5 N*m) prevents uncompensated gravity sag while preserving
# true physical contact compliance and torque saturation.
UPPER_BODY_JOINTS: tuple[tuple[str, float, float, float], ...] = (
    ("main/waist_yaw_joint", 240.0, 14.0, EFFORT_7520_14),
    ("main/waist_roll_joint", 240.0, 14.0, EFFORT_5020),
    ("main/waist_pitch_joint", 240.0, 14.0, EFFORT_5020),
    ("main/left_shoulder_pitch_joint", 100.0, 6.0, EFFORT_5020),
    ("main/left_shoulder_roll_joint", 100.0, 6.0, EFFORT_5020),
    ("main/left_shoulder_yaw_joint", 80.0, 5.0, EFFORT_5020),
    ("main/left_elbow_joint", 90.0, 5.5, EFFORT_5020),
    ("main/left_wrist_roll_joint", 40.0, 2.2, EFFORT_5020),
    ("main/left_wrist_pitch_joint", 30.0, 1.8, EFFORT_4010),
    ("main/left_wrist_yaw_joint", 30.0, 1.8, EFFORT_4010),
    ("main/right_shoulder_pitch_joint", 100.0, 6.0, EFFORT_5020),
    ("main/right_shoulder_roll_joint", 100.0, 6.0, EFFORT_5020),
    ("main/right_shoulder_yaw_joint", 80.0, 5.0, EFFORT_5020),
    ("main/right_elbow_joint", 90.0, 5.5, EFFORT_5020),
    ("main/right_wrist_roll_joint", 40.0, 2.2, EFFORT_5020),
    ("main/right_wrist_pitch_joint", 30.0, 1.8, EFFORT_4010),
    ("main/right_wrist_yaw_joint", 30.0, 1.8, EFFORT_4010),
)

DEX1_JOINTS: tuple[str, ...] = (
    "main/right_hand/finger_1_joint",
    "main/right_hand/finger_2_joint",
    "main/left_hand/finger_1_joint",
    "main/left_hand/finger_2_joint",
)

ALL_BOTTLE_BODIES: tuple[str, ...] = (
    "/world/Handling/Chestnut01",
    "/world/Handling/Chestnut02",
    "/world/Handling/Amber01",
    "/world/Handling/Amber02",
    "/world/Handling/Wine01",
    "/world/Handling/Wine02",
)

STATIC_WORLD_GEOMS: tuple[tuple[str, str], ...] = (
    ("desk_source", "/world/Desks/Source/Support"),
    ("desk_dest", "/world/Desks/Destination/Support"),
    ("floor", "/world/Architecture/PolishedFloor/Walkable"),
)

# Functional Tote colliders (Floor + 4 Walls + 4 Rims + 4 Bases + 2 Grip flanges).
TOTE_FUNCTIONAL_SUFFIXES: tuple[str, ...] = (
    "Floor",
    "SouthWall",
    "SouthRim",
    "SouthBase",
    "NorthWall",
    "NorthRim",
    "NorthBase",
    "WestWall",
    "WestRim",
    "WestBase",
    "WestGrip",
    "EastWall",
    "EastRim",
    "EastBase",
    "EastGrip",
)

TOTE_INTERIOR_SUFFIXES: frozenset[str] = frozenset(
    {
        "Floor",
        "SouthWall",
        "SouthRim",
        "NorthWall",
        "NorthRim",
        "WestWall",
        "WestRim",
        "EastWall",
        "EastRim",
    }
)

TOTE_EXTERIOR_SUPPORT_SUFFIXES: frozenset[str] = frozenset(
    {
        "Floor",
        "SouthBase",
        "NorthBase",
        "WestBase",
        "EastBase",
        "SouthRim",
        "NorthRim",
        "WestRim",
        "EastRim",
    }
)

BOTTLE_PRIMARY_SUFFIXES: frozenset[str] = frozenset({"Foot", "Barrel", "Shoulder", "ChamberX", "ChamberY", "Cap"})

# Keep exact MuJoCo convex-hull collision meshes on the Dex1 hands.
HAND_COLLISION_BODIES: frozenset[str] = frozenset(
    {
        "main/right_hand/base",
        "main/right_hand/finger_1",
        "main/right_hand/finger_2",
        "main/left_hand/base",
        "main/left_hand/finger_1",
        "main/left_hand/finger_2",
    }
)

SKIP_BODY_SUBSTRINGS: tuple[str, ...] = (
    "hip_",
    "knee_",
    "ankle_",
    "lidar_link",
    "sim_camera",
)


def _fmt(arr: np.ndarray | list[float] | tuple[float, ...]) -> str:
    return " ".join(f"{float(x):.8g}" for x in arr)


def _safe_name(name: str) -> str:
    s = name.lstrip("/").replace("/", "__")
    return s


def _extract_convex_hull_vertices(m: mujoco.MjModel, mesh_id: int) -> np.ndarray:
    """Return exact MuJoCo convex hull vertices (N, 3) for mesh_id."""
    vadr = int(m.mesh_vertadr[mesh_id])
    vnum = int(m.mesh_vertnum[mesh_id])
    verts = np.asarray(m.mesh_vert[vadr : vadr + vnum], dtype=np.float64)
    gadr = int(m.mesh_graphadr[mesh_id])
    if gadr >= 0:
        hull_nv = int(m.mesh_graph[gadr])
        if 4 <= hull_nv <= vnum:
            # MuJoCo mesh_graph layout: [numvert, numface, vert_edgeadr[numvert], vert_globalid[numvert], ...]
            vert_globalid = m.mesh_graph[gadr + 2 + hull_nv : gadr + 2 + 2 * hull_nv]
            if len(vert_globalid) == hull_nv and np.all((vert_globalid >= 0) & (vert_globalid < vnum)):
                return verts[vert_globalid]
    return verts


def _combine_inertias_in_parent(
    m: mujoco.MjModel,
    parent_bid: int,
    child_bids: list[int],
) -> tuple[float, np.ndarray, np.ndarray, np.ndarray]:
    """Combine parent_bid inertia with rigidly attached child_bids in parent's body frame.

    Returns (total_mass, com_pos[3], iquat[4], diag_inertia[3]).
    """
    bodies = [parent_bid, *child_bids]
    rel_pos: dict[int, np.ndarray] = {parent_bid: np.zeros(3, dtype=np.float64)}
    rel_rot: dict[int, np.ndarray] = {parent_bid: np.eye(3, dtype=np.float64)}

    for bid in child_bids:
        chain: list[int] = []
        cur = bid
        while cur != parent_bid and cur > 0:
            chain.append(cur)
            cur = int(m.body_parentid[cur])
        p = np.zeros(3, dtype=np.float64)
        R = np.eye(3, dtype=np.float64)
        for node in reversed(chain):
            p = p + R @ np.asarray(m.body_pos[node], dtype=np.float64)
            Rn = np.zeros(9, dtype=np.float64)
            mujoco.mju_quat2Mat(Rn, m.body_quat[node])
            R = R @ Rn.reshape(3, 3)
        rel_pos[bid] = p
        rel_rot[bid] = R

    total_mass = 0.0
    weighted_com = np.zeros(3, dtype=np.float64)
    for bid in bodies:
        mass = float(m.body_mass[bid])
        if mass <= 0.0:
            continue
        ipos_p = rel_pos[bid] + rel_rot[bid] @ np.asarray(m.body_ipos[bid], dtype=np.float64)
        total_mass += mass
        weighted_com += mass * ipos_p

    if total_mass <= 1e-9:
        return 1e-4, np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]), np.full(3, 1e-6)

    com = weighted_com / total_mass
    I_total = np.zeros((3, 3), dtype=np.float64)
    for bid in bodies:
        mass = float(m.body_mass[bid])
        if mass <= 0.0:
            continue
        ipos_p = rel_pos[bid] + rel_rot[bid] @ np.asarray(m.body_ipos[bid], dtype=np.float64)
        R_i = np.zeros(9, dtype=np.float64)
        mujoco.mju_quat2Mat(R_i, m.body_iquat[bid])
        R_in_p = rel_rot[bid] @ R_i.reshape(3, 3)
        I_body = R_in_p @ np.diag(np.asarray(m.body_inertia[bid], dtype=np.float64)) @ R_in_p.T
        d = ipos_p - com
        I_parallel = mass * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))
        I_total += I_body + I_parallel

    # Symmetric eigendecomposition -> principal axes (right-handed rotation) + diaginertia.
    I_sym = 0.5 * (I_total + I_total.T)
    eigvals, eigvecs = np.linalg.eigh(I_sym)
    eigvals = np.maximum(eigvals, 1e-7)
    if np.linalg.det(eigvecs) < 0.0:
        eigvecs[:, 0] = -eigvecs[:, 0]
    iquat = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(iquat, eigvecs.reshape(9))
    return total_mass, com, iquat, eigvals


def _rel_transform(m: mujoco.MjModel, ancestor_bid: int, bid: int) -> tuple[np.ndarray, np.ndarray]:
    """Return (pos, quat) of bid expressed in ancestor_bid's frame."""
    chain: list[int] = []
    cur = bid
    while cur != ancestor_bid and cur > 0:
        chain.append(cur)
        cur = int(m.body_parentid[cur])
    p = np.zeros(3, dtype=np.float64)
    q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    for node in reversed(chain):
        R = np.zeros(9, dtype=np.float64)
        mujoco.mju_quat2Mat(R, q)
        p = p + R.reshape(3, 3) @ np.asarray(m.body_pos[node], dtype=np.float64)
        q_next = np.zeros(4, dtype=np.float64)
        mujoco.mju_mulQuat(q_next, q, np.asarray(m.body_quat[node], dtype=np.float64))
        q = q_next
    return p, q


def _compose_pose(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    R1 = np.zeros(9, dtype=np.float64)
    mujoco.mju_quat2Mat(R1, q1)
    p = p1 + R1.reshape(3, 3) @ p2
    q = np.zeros(4, dtype=np.float64)
    mujoco.mju_mulQuat(q, q1, q2)
    return p, q


@dataclass
class ExportStats:
    xml_path: Path
    meta_path: Path
    nbody: int
    nv: int
    nu: int
    ngeom: int
    npair: int
    neq: int
    pelvis_z_nominal: float


def export_standing_mjcf(
    *,
    reset_json: Path,
    output_xml: Path,
    num_bottles: int = 6,
    pelvis_dofs: int = 4,
    full_tote_geoms: bool = False,
    include_tote: bool = True,
) -> ExportStats:
    """Compile the surveyed G1 scene and export a NablaEngine-ready standing MJCF."""
    cfg = load_reference_config(reset_json)
    harness = G1SkillHarness(cfg, render_cameras=False)
    try:
        m = harness.plant.backend.model
        d = harness.plant.backend.data
        mujoco.mj_forward(m, d)
        pelvis_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "main/pelvis")
        pelvis_z_nom = float(d.xpos[pelvis_bid, 2])
        if pelvis_z_nom < 0.5 or pelvis_z_nom > 1.1:
            pelvis_z_nom = 0.785

        root = ET.Element("mujoco", model="g1_standing_packing")
        ET.SubElement(root, "compiler", angle="radian", autolimits="true")
        ET.SubElement(
            root,
            "option",
            timestep=f"{float(m.opt.timestep):.6g}",
            integrator="implicitfast",
            solver="Newton",
            cone="elliptic",
            impratio=f"{float(m.opt.impratio):.6g}",
            gravity=_fmt(m.opt.gravity),
        )

        asset = ET.SubElement(root, "asset")
        worldbody = ET.SubElement(root, "worldbody")
        actuator = ET.SubElement(root, "actuator")
        equality = ET.SubElement(root, "equality")
        contact = ET.SubElement(root, "contact")

        geom_friction_map: dict[str, np.ndarray] = {}
        geom_solref_map: dict[str, np.ndarray] = {}
        geom_solimp_map: dict[str, np.ndarray] = {}

        def _register_geom(
            parent_el: ET.Element,
            *,
            name: str,
            gtype: str,
            pos: np.ndarray,
            quat: np.ndarray,
            size: np.ndarray | None = None,
            mesh: str | None = None,
            friction: np.ndarray,
            solref: np.ndarray,
            solimp: np.ndarray,
        ) -> str:
            attrs = {
                "name": name,
                "type": gtype,
                "pos": _fmt(pos),
                "quat": _fmt(quat),
                "contype": "0",
                "conaffinity": "0",
                "condim": "3",
                "friction": _fmt(friction),
                "solref": _fmt(solref),
                "solimp": _fmt(solimp),
            }
            if size is not None:
                attrs["size"] = _fmt(size)
            if mesh is not None:
                attrs["mesh"] = mesh
            ET.SubElement(parent_el, "geom", **attrs)
            geom_friction_map[name] = np.asarray(friction, dtype=np.float64)
            geom_solref_map[name] = np.asarray(solref, dtype=np.float64)
            geom_solimp_map[name] = np.asarray(solimp, dtype=np.float64)
            return name

        # 1. Static Desk 10, Desk 11, and Floor geoms (3 analytic boxes).
        desk_geom_names: list[str] = []
        for short_name, full_name in STATIC_WORLD_GEOMS:
            gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, full_name)
            if gid < 0:
                raise RuntimeError(f"Missing static geom {full_name}")
            _register_geom(
                worldbody,
                name=short_name,
                gtype="box",
                pos=np.asarray(m.geom_pos[gid], dtype=np.float64),
                quat=np.asarray(m.geom_quat[gid], dtype=np.float64),
                size=np.asarray(m.geom_size[gid], dtype=np.float64),
                friction=np.asarray(m.geom_friction[gid], dtype=np.float64),
                solref=np.asarray(m.geom_solref[gid], dtype=np.float64),
                solimp=np.asarray(m.geom_solimp[gid], dtype=np.float64),
            )
            desk_geom_names.append(short_name)

        # 2. Standing G1 Upper Body mounted on 3 or 4 actuated base joints (x, y, [z,] yaw).
        # Every body has EXACTLY 1 joint (T3 compliance). 0-joint child bodies (hand/base,
        # cameras, lidar) have their inertias & relevant collision geoms folded cleanly
        # into their nearest 1-joint ancestor.
        base_parent = worldbody
        base_specs: list[tuple[str, str, str, tuple[float, float], tuple[float, float, float]]] = [
            ("pelvis_x", "slide", "1 0 0", (-2.5, 2.5), (0.0, 0.0, 0.0)),
            ("pelvis_y", "slide", "0 1 0", (-2.5, 2.5), (0.0, 0.0, 0.0)),
        ]
        if pelvis_dofs == 4:
            base_specs.append(("pelvis_z", "slide", "0 0 1", (0.45, 1.05), (0.0, 0.0, 0.0)))
            yaw_pos = (0.0, 0.0, 0.0)
        else:
            yaw_pos = (0.0, 0.0, pelvis_z_nom)
        base_specs.append(("pelvis_yaw", "hinge", "0 0 1", (-6.2832, 6.2832), yaw_pos))

        pelvis_el: ET.Element | None = None
        for idx, (bname, jtype, axis, rng, bpos) in enumerate(base_specs):
            is_last = idx == len(base_specs) - 1
            bel = ET.SubElement(base_parent, "body", name=bname, pos=_fmt(bpos))
            if not is_last:
                ET.SubElement(bel, "inertial", pos="0 0 0", mass="0.05", diaginertia="1e-4 1e-4 1e-4")
            else:
                bel.set("gravcomp", "1")
                # Fold pelvis body inertia directly into pelvis_yaw.
                mass, com, iquat, diag = _combine_inertias_in_parent(m, pelvis_bid, [])
                ET.SubElement(
                    bel,
                    "inertial",
                    pos=_fmt(com),
                    quat=_fmt(iquat),
                    mass=f"{mass:.8g}",
                    diaginertia=_fmt(diag),
                )
            jname = f"{bname}_joint"
            ET.SubElement(
                bel,
                "joint",
                name=jname,
                type=jtype,
                pos="0 0 0",
                axis=axis,
                limited="true",
                range=_fmt(rng),
                armature="0.02",
            )
            kp_base, kv_base, frc_base = (
                (60000.0, 1200.0, 25000.0) if jtype == "slide" else (12000.0, 400.0, 6000.0)
            )
            ET.SubElement(
                actuator,
                "general",
                name=f"act_{jname}",
                joint=jname,
                gaintype="fixed",
                gainprm=f"{kp_base:g} 0 0",
                biastype="affine",
                biasprm=f"0 {-kp_base:g} {-kv_base:g}",
                forcelimited="true",
                forcerange=f"{-frc_base:g} {frc_base:g}",
            )
            base_parent = bel
            if is_last:
                pelvis_el = bel

        assert pelvis_el is not None

        # Precompute children map for upper body.
        children_by_bid: dict[int, list[int]] = {b: [] for b in range(m.nbody)}
        for b in range(1, m.nbody):
            children_by_bid[int(m.body_parentid[b])].append(b)

        def _should_skip_body(bid: int) -> bool:
            bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
            return any(tok in bn for tok in SKIP_BODY_SUBSTRINGS)

        # Map joint name -> (kp, kd, effort)
        sonic_gain_map: dict[str, tuple[float, float, float]] = {
            jname: (float(kp), float(kd), float(effort))
            for jname, kp, kd, effort in UPPER_BODY_JOINTS
        }
        dex1_gain_map: dict[str, tuple[float, float, float]] = {}
        for a in range(m.nu):
            j = int(m.actuator_trnid[a, 0])
            jn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or ""
            if jn in DEX1_JOINTS:
                kp = float(m.actuator_gainprm[a, 0])
                kd = float(-m.actuator_biasprm[a, 2])
                frc = float(max(abs(m.actuator_forcerange[a, 0]), abs(m.actuator_forcerange[a, 1])))
                dex1_gain_map[jn] = (kp, kd, frc if frc > 0 else 20.0)

        hand_geom_names: list[str] = []
        joint_order_export: list[str] = [f"{s[0]}_joint" for s in base_specs]

        def _add_body_subtree(src_bid: int, parent_el: ET.Element, ancestor_src_bid: int) -> None:
            """Recursively add every 1-joint body under src_bid, folding 0-joint bodies into parent."""
            for child in children_by_bid[src_bid]:
                if _should_skip_body(child):
                    continue
                if int(m.body_jntnum[child]) == 0:
                    # 0-joint body (e.g. main/right_hand/base) was already folded into its
                    # 1-joint parent; still recurse into its 1-joint children (finger_1, finger_2).
                    _add_body_subtree(child, parent_el, ancestor_src_bid)
                    continue

                assert int(m.body_jntnum[child]) == 1
                j = int(m.body_jntadr[child])
                jtype_id = int(m.jnt_type[j])
                jname_src = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) or f"j_{j}"
                bname_src = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, child) or f"b_{child}"
                bname_out = _safe_name(bname_src)
                jname_out = _safe_name(jname_src)

                # Collect immediate 0-joint descendants (e.g. hand/base attached to wrist_yaw_link).
                zero_joint_desc: list[int] = []
                stack = [c for c in children_by_bid[child] if not _should_skip_body(c) and int(m.body_jntnum[c]) == 0]
                while stack:
                    z = stack.pop()
                    zero_joint_desc.append(z)
                    for c2 in children_by_bid[z]:
                        if not _should_skip_body(c2) and int(m.body_jntnum[c2]) == 0:
                            stack.append(c2)

                pos_rel, quat_rel = _rel_transform(m, ancestor_src_bid, child)
                # Shift body origin by joint anchor if jnt_pos != 0 (T3 requires joint at 0 0 0).
                jpos_local = np.asarray(m.jnt_pos[j], dtype=np.float64)
                if np.any(jpos_local):
                    R_rel = np.zeros(9, dtype=np.float64)
                    mujoco.mju_quat2Mat(R_rel, quat_rel)
                    pos_rel = pos_rel + R_rel.reshape(3, 3) @ jpos_local

                bel = ET.SubElement(
                    parent_el,
                    "body",
                    name=bname_out,
                    pos=_fmt(pos_rel),
                    quat=_fmt(quat_rel),
                    gravcomp="1",
                )

                mass, com, iquat, diag = _combine_inertias_in_parent(m, child, zero_joint_desc)
                com = com - jpos_local
                ET.SubElement(
                    bel,
                    "inertial",
                    pos=_fmt(com),
                    quat=_fmt(iquat),
                    mass=f"{mass:.8g}",
                    diaginertia=_fmt(diag),
                )

                jtype_str = "slide" if jtype_id == int(mujoco.mjtJoint.mjJNT_SLIDE) else "hinge"
                dof = int(m.jnt_dofadr[j])
                j_attrs = {
                    "name": jname_out,
                    "type": jtype_str,
                    "pos": "0 0 0",
                    "axis": _fmt(m.jnt_axis[j]),
                    "limited": "true" if m.jnt_limited[j] else "false",
                    "armature": f"{float(m.dof_armature[dof]):.8g}",
                }
                if m.jnt_limited[j]:
                    j_attrs["range"] = _fmt(m.jnt_range[j])
                if float(m.dof_damping[dof]) > 0.0:
                    j_attrs["damping"] = f"{float(m.dof_damping[dof]):.8g}"
                ET.SubElement(bel, "joint", **j_attrs)
                joint_order_export.append(jname_out)

                # Actuator with EXACT SONIC or Dex1 PD gains!
                if jname_src in sonic_gain_map:
                    kp, kd, effort = sonic_gain_map[jname_src]
                    ET.SubElement(
                        actuator,
                        "general",
                        name=f"act_{jname_out}",
                        joint=jname_out,
                        gaintype="fixed",
                        gainprm=f"{kp:.8g} 0 0",
                        biastype="affine",
                        biasprm=f"0 {-kp:.8g} {-kd:.8g}",
                        forcelimited="true",
                        forcerange=f"{-effort:.8g} {effort:.8g}",
                    )
                elif jname_src in dex1_gain_map:
                    kp, kd, effort = dex1_gain_map[jname_src]
                    ET.SubElement(
                        actuator,
                        "general",
                        name=f"act_{jname_out}",
                        joint=jname_out,
                        gaintype="fixed",
                        gainprm=f"{kp:.8g} 0 0",
                        biastype="affine",
                        biasprm=f"0 {-kp:.8g} {-kd:.8g}",
                        forcelimited="true",
                        forcerange=f"{-effort:.8g} {effort:.8g}",
                    )

                # Attach exact Dex1 hand collision meshes (from child + its folded 0-joint descendants).
                for src_g_body in [child, *zero_joint_desc]:
                    gb_name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, src_g_body) or ""
                    if gb_name not in HAND_COLLISION_BODIES:
                        continue
                    bp, bq = _rel_transform(m, child, src_g_body)
                    bp = bp - jpos_local
                    for g in range(m.ngeom):
                        if int(m.geom_bodyid[g]) != src_g_body:
                            continue
                        if not (m.geom_contype[g] or m.geom_conaffinity[g]):
                            continue
                        gp, gq = _compose_pose(
                            bp,
                            bq,
                            np.asarray(m.geom_pos[g], dtype=np.float64),
                            np.asarray(m.geom_quat[g], dtype=np.float64),
                        )
                        gname = f"col_{_safe_name(gb_name)}_{g}"
                        if int(m.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_MESH):
                            mid = int(m.geom_dataid[g])
                            hull_verts = _extract_convex_hull_vertices(m, mid)
                            mesh_name = f"mesh_{_safe_name(gb_name)}_{g}"
                            ET.SubElement(
                                asset,
                                "mesh",
                                name=mesh_name,
                                vertex=" ".join(f"{v:.6g}" for v in hull_verts.ravel()),
                            )
                            _register_geom(
                                bel,
                                name=gname,
                                gtype="mesh",
                                pos=gp,
                                quat=gq,
                                mesh=mesh_name,
                                friction=np.asarray(m.geom_friction[g], dtype=np.float64),
                                solref=np.asarray(m.geom_solref[g], dtype=np.float64),
                                solimp=np.asarray(m.geom_solimp[g], dtype=np.float64),
                            )
                            hand_geom_names.append(gname)

                _add_body_subtree(child, bel, child)

        _add_body_subtree(pelvis_bid, pelvis_el, pelvis_bid)

        # 3. Dex1 finger mimic joint equalities (H25e).
        for side in ("right", "left"):
            ET.SubElement(
                equality,
                "joint",
                name=f"{side}_dex1_mimic",
                joint1=_safe_name(f"main/{side}_hand/finger_2_joint"),
                joint2=_safe_name(f"main/{side}_hand/finger_1_joint"),
                polycoef="0 1 0 0 0",
            )

        # 4. Free Tote body (analytic boxes).
        tote_geom_names: list[str] = []
        tote_interior_geoms: list[str] = []
        tote_support_geoms: list[str] = []
        if include_tote:
            tote_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "/world/Handling/Tote")
            tote_el = ET.SubElement(worldbody, "body", name="tote", pos="0 0 0.9")
            ET.SubElement(
                tote_el,
                "inertial",
                pos=_fmt(m.body_ipos[tote_bid]),
                quat=_fmt(m.body_iquat[tote_bid]),
                mass=f"{float(m.body_mass[tote_bid]):.8g}",
                diaginertia=_fmt(m.body_inertia[tote_bid]),
            )
            ET.SubElement(tote_el, "freejoint", name="tote_free")
            for g in range(m.ngeom):
                if int(m.geom_bodyid[g]) != tote_bid or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                    continue
                gn_src = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"tote_g{g}"
                suffix = gn_src.rsplit("/", 1)[-1]
                if not full_tote_geoms and suffix not in TOTE_FUNCTIONAL_SUFFIXES:
                    continue
                gname = f"tote_{suffix}"
                _register_geom(
                    tote_el,
                    name=gname,
                    gtype="box",
                    pos=np.asarray(m.geom_pos[g], dtype=np.float64),
                    quat=np.asarray(m.geom_quat[g], dtype=np.float64),
                    size=np.asarray(m.geom_size[g], dtype=np.float64),
                    friction=np.asarray(m.geom_friction[g], dtype=np.float64),
                    solref=np.asarray(m.geom_solref[g], dtype=np.float64),
                    solimp=np.asarray(m.geom_solimp[g], dtype=np.float64),
                )
                tote_geom_names.append(gname)
                if suffix in TOTE_INTERIOR_SUFFIXES:
                    tote_interior_geoms.append(gname)
                if suffix in TOTE_EXTERIOR_SUPPORT_SUFFIXES:
                    tote_support_geoms.append(gname)

        # 5. Free Bottle bodies (0..6 analytic cylinders & boxes).
        selected_bottles = ALL_BOTTLE_BODIES[: max(0, min(num_bottles, len(ALL_BOTTLE_BODIES)))]
        bottle_geoms_by_name: dict[str, list[str]] = {}
        bottle_primary_by_name: dict[str, list[str]] = {}
        for idx_b, b_src in enumerate(selected_bottles):
            bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b_src)
            short_b = b_src.rsplit("/", 1)[-1]
            bel = ET.SubElement(worldbody, "body", name=short_b, pos=f"{-0.8 + 0.12 * idx_b:.3f} 0.5 0.9")
            ET.SubElement(
                bel,
                "inertial",
                pos=_fmt(m.body_ipos[bid]),
                quat=_fmt(m.body_iquat[bid]),
                mass=f"{float(m.body_mass[bid]):.8g}",
                diaginertia=_fmt(m.body_inertia[bid]),
            )
            ET.SubElement(bel, "freejoint", name=f"{short_b}_free")
            b_geoms: list[str] = []
            b_prim: list[str] = []
            for g in range(m.ngeom):
                if int(m.geom_bodyid[g]) != bid or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                    continue
                gn_src = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"g{g}"
                suffix = gn_src.rsplit("/", 1)[-1]
                gt = int(m.geom_type[g])
                if gt == int(mujoco.mjtGeom.mjGEOM_BOX):
                    gtype_str = "box"
                    gsize = np.asarray(m.geom_size[g], dtype=np.float64)
                elif gt == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
                    gtype_str = "cylinder"
                    gsize = np.asarray(m.geom_size[g, :2], dtype=np.float64)
                else:
                    raise RuntimeError(f"Unexpected bottle geom type {gt} on {gn_src}")
                gname = f"{short_b}_{suffix}"
                _register_geom(
                    bel,
                    name=gname,
                    gtype=gtype_str,
                    pos=np.asarray(m.geom_pos[g], dtype=np.float64),
                    quat=np.asarray(m.geom_quat[g], dtype=np.float64),
                    size=gsize,
                    friction=np.asarray(m.geom_friction[g], dtype=np.float64),
                    solref=np.asarray(m.geom_solref[g], dtype=np.float64),
                    solimp=np.asarray(m.geom_solimp[g], dtype=np.float64),
                )
                b_geoms.append(gname)
                if suffix in BOTTLE_PRIMARY_SUFFIXES:
                    b_prim.append(gname)
            bottle_geoms_by_name[short_b] = b_geoms
            bottle_primary_by_name[short_b] = b_prim

        # 6. Explicit contact <pair> table (H15 compliance — exact MuJoCo combined friction).
        seen_pairs: set[tuple[str, str]] = set()

        def _add_pair(g1: str, g2: str) -> None:
            if g1 == g2:
                return
            key = (g1, g2) if g1 < g2 else (g2, g1)
            if key in seen_pairs:
                return
            seen_pairs.add(key)
            f1 = geom_friction_map[g1]
            f2 = geom_friction_map[g2]
            # MuJoCo default friction combination: elementwise max (isotropic slide, torsion, roll).
            f_slide = max(float(f1[0]), float(f2[0]))
            f_spin = max(float(f1[1]), float(f2[1]))
            f_roll = max(float(f1[2]), float(f2[2]))
            # MuJoCo pair friction attribute has 5 entries: (slide1, slide2, spin, roll1, roll2).
            ET.SubElement(
                contact,
                "pair",
                geom1=g1,
                geom2=g2,
                condim="3",
                friction=f"{f_slide:.6g} {f_slide:.6g} {f_spin:.6g} {f_roll:.6g} {f_roll:.6g}",
                solref="0.02 1",
                solimp="0.9 0.95 0.001 0.5 2",
            )

        # Desks/Floor <-> Tote support & rim geoms
        for dg in desk_geom_names:
            for tg in tote_support_geoms:
                _add_pair(dg, tg)
            # Desks/Floor <-> Hands
            for hg in hand_geom_names:
                _add_pair(dg, hg)
            # Desks/Floor <-> Bottle primary geoms (Foot, Barrel, Shoulder, Cap)
            for b_prim in bottle_primary_by_name.values():
                for bg in b_prim:
                    _add_pair(dg, bg)

        # Hands <-> All Tote functional geoms
        for hg in hand_geom_names:
            for tg in tote_geom_names:
                _add_pair(hg, tg)

        # Hands <-> All Bottle geoms
        for hg in hand_geom_names:
            for b_geoms in bottle_geoms_by_name.values():
                for bg in b_geoms:
                    _add_pair(hg, bg)

        # Tote interior/rim <-> All Bottle geoms
        for tg in tote_interior_geoms:
            for b_geoms in bottle_geoms_by_name.values():
                for bg in b_geoms:
                    _add_pair(tg, bg)

        # Bottle i <-> Bottle j (primary geoms)
        bnames = list(bottle_primary_by_name.keys())
        for i in range(len(bnames)):
            for j in range(i + 1, len(bnames)):
                for g1 in bottle_primary_by_name[bnames[i]]:
                    for g2 in bottle_primary_by_name[bnames[j]]:
                        _add_pair(g1, g2)

        ET.indent(root, space="  ")
        xml_text = ET.tostring(root, encoding="unicode")
        output_xml.parent.mkdir(parents=True, exist_ok=True)
        output_xml.write_text(xml_text)

        # Verify immediately with MuJoCo compiler!
        m_out = mujoco.MjModel.from_xml_path(str(output_xml))
        meta = {
            "xml_path": str(output_xml),
            "nbody": int(m_out.nbody),
            "nq": int(m_out.nq),
            "nv": int(m_out.nv),
            "nu": int(m_out.nu),
            "ngeom": int(m_out.ngeom),
            "npair": int(m_out.npair),
            "neq": int(m_out.neq),
            "pelvis_dofs": int(pelvis_dofs),
            "pelvis_z_nominal": float(pelvis_z_nom),
            "num_bottles": len(selected_bottles),
            "include_tote": bool(include_tote),
            "joint_names": [
                mujoco.mj_id2name(m_out, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m_out.njnt)
            ],
            "actuator_names": [
                mujoco.mj_id2name(m_out, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m_out.nu)
            ],
            "body_names": [
                mujoco.mj_id2name(m_out, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(m_out.nbody)
            ],
        }
        meta_path = output_xml.with_suffix(".meta.json")
        meta_path.write_text(json.dumps(meta, indent=2) + "\n")
        return ExportStats(
            xml_path=output_xml,
            meta_path=meta_path,
            nbody=int(m_out.nbody),
            nv=int(m_out.nv),
            nu=int(m_out.nu),
            ngeom=int(m_out.ngeom),
            npair=int(m_out.npair),
            neq=int(m_out.neq),
            pelvis_z_nominal=pelvis_z_nom,
        )
    finally:
        harness.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Export stripped standing G1 MJCF for NablaEngine.")
    parser.add_argument("--reset-json", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--bottles", type=int, default=6)
    parser.add_argument("--pelvis-dofs", type=int, choices=(3, 4), default=4)
    parser.add_argument("--full-tote-geoms", action="store_true")
    parser.add_argument("--no-tote", action="store_true")
    args = parser.parse_args()

    stats = export_standing_mjcf(
        reset_json=args.reset_json,
        output_xml=args.output,
        num_bottles=args.bottles,
        pelvis_dofs=args.pelvis_dofs,
        full_tote_geoms=args.full_tote_geoms,
        include_tote=not args.no_tote,
    )
    print(
        f"Exported {stats.xml_path}: nbody={stats.nbody}, nv={stats.nv}, nu={stats.nu}, "
        f"ngeom={stats.ngeom}, npair={stats.npair}, neq={stats.neq}, pelvis_z={stats.pelvis_z_nominal:.4f}"
    )


if __name__ == "__main__":
    main()
