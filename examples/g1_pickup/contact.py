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

"""Training-only Dexify geometry. Input is a free object's actual MuJoCo collision solid."""

from __future__ import annotations

import argparse
from pathlib import Path

from dexify.data.sdf_cache import SDF_EXTENT, SDF_N, query_object_sdf
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
import torch
from torch import Tensor


def bake(model: mj.MjModel, body: str) -> Tensor:
    """Union the primitive colliders in body coordinates on Dexify's fine grid."""
    line = np.linspace(-SDF_EXTENT, SDF_EXTENT, SDF_N, dtype=np.float32)
    xyz = np.stack(np.meshgrid(line, line, line, indexing="ij"), axis=-1).reshape(-1, 3)
    distance = np.full(len(xyz), np.inf, dtype=np.float32)
    for i in np.flatnonzero((model.geom_bodyid == model.body(body).id) & (model.geom_contype != 0)):
        geom = model.geom(i)
        rotation = Rotation.from_quat(geom.quat, scalar_first=True).as_matrix()
        p = (xyz - geom.pos.astype("f")) @ rotation.astype("f")
        if geom.type[0] == mj.mjtGeom.mjGEOM_BOX:
            delta = np.abs(p) - geom.size
        elif geom.type[0] == mj.mjtGeom.mjGEOM_CYLINDER:
            delta = np.stack(
                (np.linalg.norm(p[:, :2], axis=1) - geom.size[0], np.abs(p[:, 2]) - geom.size[1]),
                axis=1,
            )
        else:
            raise ValueError(f"Unsupported collision solid {geom.name}")
        field = np.linalg.norm(np.maximum(delta, 0), axis=-1) + np.minimum(delta.max(-1), 0)
        np.minimum(distance, field, out=distance)
    d = distance.reshape((SDF_N,) * 3)
    gradients = np.stack(np.gradient(d, line, line, line))
    gradients /= np.maximum(1e-8, np.linalg.norm(gradients, axis=0))
    return torch.from_numpy(np.concatenate([d[None], gradients]).reshape(4, -1))


class ContactField:
    """One full-resolution Dexify grid for a rigid object."""

    def __init__(self, grid: Tensor) -> None:
        self.grid = grid
        self.lo = torch.zeros(1, 3, dtype=torch.long)
        self.dim = torch.full_like(self.lo, SDF_N)
        self.start = torch.zeros(1, dtype=torch.long)

    def __call__(self, probes: Tensor, position: Tensor, rotation: Tensor) -> Tensor:
        slot = self.start.expand(probes.shape[0])
        result: Tensor = query_object_sdf(
            probes,
            position,
            rotation,
            slot,
            self.grid,
            self.lo,
            self.dim,
            self.start,
            self.start,
            channels=4,
        )
        return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    parser.add_argument("body")
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    torch.save(bake(mj.MjModel.from_binary_path(str(args.model)), args.body), args.out)
