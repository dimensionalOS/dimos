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

import json
from pathlib import Path
import shutil

import av
import cv2
import numpy as np

f = Path.cwd() / "reference"
a = f.parent / "inputs"
a.mkdir()
with av.open(str(a / "walk.mp4"), "w") as movie:
    stream = movie.add_stream("libx264", rate=4)
    stream.width, stream.height = 1280, 800
    stream.pix_fmt = "yuv420p"
    stream.options = {"crf": "12", "preset": "slow"}
    for i in range(30):
        frame = f / "frames" / f"{i:02}.png"
        im = cv2.imread(str(frame))
        if im is None:
            raise FileNotFoundError(frame)
        movie.mux(
            stream.encode(
                av.VideoFrame.from_ndarray(np.asarray(im, dtype=np.uint8), format="bgr24")
            )
        )
    movie.mux(stream.encode())
shutil.copyfile(f / "lidar.npy", a / "lidar.npy")
anchors = dict(family="DICT_4X4_50", reference=4, width_m=0.1, verify=9, verify_width_m=0.1)
(a / "reserved.json").write_text("[[18, 29]]\n")
# One externally surveyed marker. No object dimensions enter the calibration.
focal = 1280 * 29 / 36
(a / "known.json").write_text(
    json.dumps(
        dict(
            anchors=anchors,
            lidar_from_tag=dict(
                translation_m=json.loads((f / "marker.json").read_bytes()),
                rotation_xyzw=[0, 0, 0, 1],
            ),
            intrinsics=dict(fx=focal, fy=focal, cx=639.5, cy=399.5, width=1280, height=800),
        )
    )
)
(a / "tags.json").write_text(json.dumps(dict(anchors=anchors), indent=2))
