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

"""The compiled world's bodies, joints, sites and shapes in one file (an 8-byte header length, a JSON header naming each array's dtype, shape and offset, then the arrays' little-endian bytes), which a native sensor reads (sim2_livox's shapes.rs) to pose and cast the world without a MuJoCo of its own."""

import json
from pathlib import Path
import struct
import tempfile

import mujoco
import numpy as np
from numpy.typing import NDArray

# The key the world announces this file's path under, on its world entity.
SHAPES = "shapes"

_DTYPES = {np.dtype("<f8"): "f64", np.dtype("<f4"): "f32", np.dtype("<i4"): "i32"}


def _alpha(model: mujoco.MjModel) -> NDArray[np.float32]:
    """Each geom's alpha, its material's when it has one, as mj_ray and RayScene read it."""
    alpha = model.geom_rgba[:, 3].astype("<f4")
    material = model.geom_matid
    has = material >= 0
    alpha[has] = model.mat_rgba[material[has], 3]
    return alpha


def _arrays(model: mujoco.MjModel) -> dict[str, NDArray[np.generic]]:
    f64, i32 = "<f8", "<i4"
    return {
        "gravity": model.opt.gravity.astype(f64),
        "qpos0": model.qpos0.astype(f64),
        "body_parent": model.body_parentid.astype(i32),
        "body_pos": model.body_pos.astype(f64),
        "body_quat": model.body_quat.astype(f64),
        "body_mocap": model.body_mocapid.astype(i32),
        "body_jntadr": model.body_jntadr.astype(i32),
        "body_jntnum": model.body_jntnum.astype(i32),
        "body_weld": model.body_weldid.astype(i32),
        "body_geomnum": model.body_geomnum.astype(i32),
        "jnt_type": model.jnt_type.astype(i32),
        "jnt_qposadr": model.jnt_qposadr.astype(i32),
        "jnt_pos": model.jnt_pos.astype(f64),
        "jnt_axis": model.jnt_axis.astype(f64),
        "site_body": model.site_bodyid.astype(i32),
        "site_pos": model.site_pos.astype(f64),
        "site_quat": model.site_quat.astype(f64),
        "geom_body": model.geom_bodyid.astype(i32),
        "geom_type": model.geom_type.astype(i32),
        "geom_group": model.geom_group.astype(i32),
        "geom_alpha": _alpha(model),
        "geom_size": model.geom_size.astype(f64),
        "geom_rbound": model.geom_rbound.astype(f64),
        "geom_pos": model.geom_pos.astype(f64),
        "geom_quat": model.geom_quat.astype(f64),
        "geom_mesh": model.geom_dataid.astype(i32),
        "mesh_vertadr": model.mesh_vertadr.astype(i32),
        "mesh_vertnum": model.mesh_vertnum.astype(i32),
        "mesh_faceadr": model.mesh_faceadr.astype(i32),
        "mesh_facenum": model.mesh_facenum.astype(i32),
        "mesh_vert": model.mesh_vert.astype("<f4"),
        "mesh_face": model.mesh_face.astype(i32),
    }


def _names(model: mujoco.MjModel, kind: mujoco.mjtObj, count: int) -> list[str]:
    return [mujoco.mj_id2name(model, kind, index) or "" for index in range(count)]


def write_world_shapes(model: mujoco.MjModel, path: Path) -> None:
    """Write ``model``'s shapes to ``path`` so a reader sees all of it or none."""
    arrays = _arrays(model)
    header: dict[str, object] = {
        "names": {
            "body": _names(model, mujoco.mjtObj.mjOBJ_BODY, model.nbody),
            "joint": _names(model, mujoco.mjtObj.mjOBJ_JOINT, model.njnt),
            "site": _names(model, mujoco.mjtObj.mjOBJ_SITE, model.nsite),
        },
        "arrays": {},
    }
    offset, blobs = 0, []
    for name, array in arrays.items():
        contiguous = np.ascontiguousarray(array)
        header["arrays"][name] = {  # type: ignore[index]
            "dtype": _DTYPES[contiguous.dtype],
            "shape": list(contiguous.shape),
            "offset": offset,
        }
        blobs.append(contiguous.tobytes())
        offset += contiguous.nbytes
    encoded = json.dumps(header).encode()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, prefix=f"{path.name}.", suffix=".partial", delete=False
    ) as partial:
        partial.write(struct.pack("<Q", len(encoded)))
        partial.write(encoded)
        for blob in blobs:
            partial.write(blob)
    Path(partial.name).replace(path)
