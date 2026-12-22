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

"""Label a mapped walk's points by what they are: YOLOE (open-vocabulary instance segmentation) on the walk's camera frames with --classes as its prompts, each mask laid on the map points the frame saw in front (a coarse depth buffer, so a wall behind a car is not called car), and each point given the class most frames called it; writes the labels (-1 unseen or unclaimed), the class names and each point's mean camera color (NaN unseen) beside the map, in its point order."""

import argparse
from pathlib import Path

import imagecodecs
from mcap.reader import make_reader
from mcap.records import Channel, Message, Schema
from mcap.stream_reader import StreamReader
from mcap_ros2.decoder import DecoderFactory
import numpy as np
from scipy.spatial.transform import Rotation

CLASSES = [
    "car",
    "truck",
    "van",
    "bus",
    "tree",
    "bush",
    "building",
    "wall",
    "fence",
    "pole",
    "street light",
    "traffic sign",
    "trash can",
    "bicycle",
    "person",
]


def frames(mcap: Path, topic: str, info_topic: str, stride: int):
    """(stamp, compressed bytes) of every stride'th frame, and the camera's K, width and height; reads records in order, so a file cut short works up to where it ends."""
    decoders, schemas, channels = DecoderFactory(), {}, {}
    camera, out, seen = None, [], 0
    with open(mcap, "rb") as f:
        # a whole file is read through its index (its schemas may come after the channels using them); one cut short, record by record
        try:
            whole = make_reader(f, decoder_factories=[decoders]).get_summary() is not None
        except Exception:
            whole = False
        f.seek(0)
        if whole:
            for _, channel, message, decoded in make_reader(
                f, decoder_factories=[decoders]
            ).iter_decoded_messages(topics=[topic, info_topic]):
                if channel.topic == info_topic and camera is None:
                    camera = (
                        np.array(decoded.k, dtype=float).reshape(3, 3),
                        int(decoded.width),
                        int(decoded.height),
                    )
                elif channel.topic == topic:
                    seen += 1
                    if seen % stride == 0:
                        out.append((message.log_time / 1e9, bytes(decoded.data)))
            return out, camera
        try:
            for record in StreamReader(f).records:
                if isinstance(record, Schema):
                    schemas[record.id] = record
                elif isinstance(record, Channel):
                    # a channel of no schema this reader knows (a post-processed file's own streams) is not ours
                    if record.schema_id in schemas:
                        schema = schemas[record.schema_id]
                        channels[record.id] = (
                            record,
                            decoders.decoder_for(record.message_encoding, schema),
                        )
                elif isinstance(record, Message) and record.channel_id in channels:
                    channel, decode = channels[record.channel_id]
                    if channel.topic == info_topic and camera is None:
                        info = decode(record.data)
                        camera = (
                            np.array(info.k, dtype=float).reshape(3, 3),
                            int(info.width),
                            int(info.height),
                        )
                    elif channel.topic == topic:
                        seen += 1
                        if seen % stride == 0:
                            out.append((record.log_time / 1e9, bytes(decode(record.data).data)))
        except Exception as error:
            print(f"stopped reading at: {error!r}")
    return out, camera


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("map", type=Path)
    parser.add_argument("poses", type=Path)
    parser.add_argument("mount", type=Path)
    parser.add_argument("mcap", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--model", required=True)
    parser.add_argument("--topic", default="/orbbec/color_image/compressed")
    parser.add_argument("--info-topic", default="/orbbec/color_image/camera_info")
    parser.add_argument("--stride", type=int, default=5)
    parser.add_argument("--confidence", type=float, default=0.25)
    parser.add_argument("--farthest", type=float, default=20.0)
    # depth buffer: cells of this many pixels; a point counts when within this of its cell's nearest
    parser.add_argument("--depth-cell", type=int, default=8)
    parser.add_argument("--depth-slack", type=float, default=0.5)
    parser.add_argument("--classes", nargs="+", default=CLASSES)
    args = parser.parse_args()

    from ultralytics import YOLOE

    points = np.load(args.map).astype(np.float64)
    poses = np.load(args.poses)
    mount = np.load(args.mount)
    shots, camera = frames(args.mcap, args.topic, args.info_topic, args.stride)
    if camera is None:
        raise SystemExit(f"no {args.info_topic} in {args.mcap}")
    k, width, height = camera
    print(f"{len(shots)} frames, camera {width}x{height}")

    model = YOLOE(args.model)
    model.set_classes(args.classes, model.get_text_pe(args.classes))
    votes = np.zeros((len(points), len(args.classes)), dtype=np.uint16)
    seen = np.zeros(len(points), dtype=np.uint16)
    # the colors the camera saw at each point, summed over the frames that saw it
    color_sum = np.zeros((len(points), 3), dtype=np.float32)
    from scipy.spatial import cKDTree

    tree = cKDTree(points[:, :2])
    for n, (stamp, blob) in enumerate(shots):
        i = int(np.clip(np.searchsorted(poses[:, 0], stamp), 0, len(poses) - 1))
        lidar = np.eye(4)
        lidar[:3, :3] = Rotation.from_quat(poses[i, 4:8]).as_matrix()
        lidar[:3, 3] = poses[i, 1:4]
        camera_pose = lidar @ mount
        near = np.asarray(tree.query_ball_point(camera_pose[:2, 3], args.farthest))
        if not len(near):
            continue
        to_camera = np.linalg.inv(camera_pose)
        local = points[near] @ to_camera[:3, :3].T + to_camera[:3, 3]
        front = local[:, 2] > 0.3
        near, local = near[front], local[front]
        pixel = local @ k.T
        pixel = pixel[:, :2] / pixel[:, 2:3]
        inside = (
            (pixel[:, 0] >= 0) & (pixel[:, 0] < width) & (pixel[:, 1] >= 0) & (pixel[:, 1] < height)
        )
        near, local, pixel = near[inside], local[inside], pixel[inside].astype(int)
        # only the points nearest the camera in their depth cell: those it actually saw
        cells = (pixel[:, 1] // args.depth_cell) * (width // args.depth_cell + 1) + pixel[
            :, 0
        ] // args.depth_cell
        nearest = np.full(cells.max() + 1, np.inf)
        np.minimum.at(nearest, cells, local[:, 2])
        visible = local[:, 2] < nearest[cells] + args.depth_slack
        near, pixel = near[visible], pixel[visible]
        seen[near] += 1
        image = imagecodecs.imread(blob)[..., :3]
        ih, iw = image.shape[:2]
        at_image = (
            (pixel * np.array([iw / width, ih / height])).astype(int).clip(0, [iw - 1, ih - 1])
        )
        color_sum[near] += image[at_image[:, 1], at_image[:, 0]] / 255.0
        result = model.predict(image[..., ::-1], conf=args.confidence, verbose=False)[0]
        if result.masks is None:
            continue
        masks = result.masks.data.cpu().numpy() > 0.5
        mh, mw = masks.shape[1:]
        at = (pixel * np.array([mw / width, mh / height])).astype(int).clip(0, [mw - 1, mh - 1])
        for mask, label in zip(masks, result.boxes.cls.cpu().numpy().astype(int), strict=True):
            hit = mask[at[:, 1], at[:, 0]]
            votes[near[hit], label] += 1
        if n % 100 == 0:
            print(
                f"frame {n}/{len(shots)}: {int((votes.sum(axis=1) > 0).sum()):,} points labelled so far",
                flush=True,
            )
    labels = np.where(votes.max(axis=1) > 0, votes.argmax(axis=1), -1)
    # a label needs the frames that saw the point to agree, not one stray mask
    labels[votes.max(axis=1) < np.maximum(1, seen // 4)] = -1
    colors = np.where(seen[:, None] > 0, color_sum / np.maximum(seen, 1)[:, None], np.nan).astype(
        np.float32
    )
    np.savez_compressed(
        args.out,
        labels=labels.astype(np.int16),
        classes=np.array(args.classes),
        seen=seen,
        colors=colors,
    )
    for c, name in enumerate(args.classes):
        print(f"{name}: {int((labels == c).sum()):,} points")


if __name__ == "__main__":
    main()
