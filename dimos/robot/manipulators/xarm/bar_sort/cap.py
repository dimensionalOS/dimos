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

"""Colour + depth from the wrist camera as world-frame points (link6 chain)."""

import time

import numpy as np
from scipy.spatial.transform import Rotation as SciR

CHAIN = [
    ("world", "link6"),
    ("link6", "camera_link"),
    ("camera_link", "camera_color_frame"),
    ("camera_color_frame", "camera_color_optical_frame"),
]


def _mat(t, q):
    M = np.eye(4)
    M[:3, :3] = SciR.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def camera_pose(app):
    frames = {}
    t0 = time.time()
    while time.time() - t0 < 6:
        m = app.peek_stream("tf", 2.0)
        for t in m.transforms:
            frames[(t.frame_id, t.child_frame_id)] = (t.translation, t.rotation)
        if all(e in frames for e in CHAIN):
            break
    T = np.eye(4)
    for e in CHAIN:
        T = T @ _mat(*frames[e])
    return T


def world_cloud(app, settle=1.0):
    """Returns (rgb HxWx3, world xyz HxWx3 with nan where no depth)."""
    time.sleep(settle)
    K = app.peek_stream("camera_info", 3.0).K
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    T = camera_pose(app)
    rgb = np.asarray(app.peek_stream("color_image", 3.0).data)
    d = np.asarray(app.peek_stream("depth_image", 3.0).data).astype(np.float32)
    if d.max() > 50:
        d = d / 1000.0
    H, W = d.shape
    us, vs = np.meshgrid(np.arange(W), np.arange(H))
    ok = (d > 0.12) & (d < 1.2)
    X = (us - cx) * d / fx
    Y = (vs - cy) * d / fy
    P = np.stack([X, Y, d, np.ones_like(d)], -1) @ T.T
    xyz = P[..., :3]
    xyz[~ok] = np.nan
    return rgb, xyz
