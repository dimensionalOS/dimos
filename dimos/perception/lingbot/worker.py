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

"""Run with the LingBot environment; imports no DimOS runtime or robot drivers."""

from __future__ import annotations

import argparse
from contextlib import redirect_stdout
from pathlib import Path
import sys
from typing import Any

import numpy as np

from dimos.perception.lingbot.protocol import Packet, encode_packet, read_packet


def serve(model: Any) -> None:
    output = sys.stdout.buffer
    stream = model.create_stream(output_device="cpu", depth_chunk_size=1)
    pending: list[int] = []
    output.write(encode_packet({"ready": np.array(True)}))
    output.flush()
    try:
        while (request := read_packet(sys.stdin.buffer)) is not None:
            if bool(request.get("reset", np.array(False))):
                stream.close()
                stream = model.create_stream(output_device="cpu", depth_chunk_size=1)
                pending.clear()
                response: Packet = {"reset": np.array(True)}
            else:
                pending.append(int(request["input_id"]))
                # Upstream logging must not corrupt the framed stdout protocol.
                with redirect_stdout(sys.stderr):
                    result = stream.online(request["rgb"], persistent=True)
                response = {"input_ids": np.array([], dtype=np.int64)}
                if result is not None:
                    if len(result["depth"]) != len(pending):
                        raise RuntimeError("LingBot output/input count mismatch")
                    response = {
                        "input_ids": np.asarray(pending, dtype=np.int64),
                        "depth": np.asarray(result["depth"], dtype=np.float32),
                        "confidence": np.asarray(result["depth_conf"], dtype=np.float32),
                    }
                    pending.clear()
            output.write(encode_packet(response))
            output.flush()
    finally:
        stream.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--model-config", type=Path, required=True)
    parser.add_argument("--max-frames", type=int, default=256)
    args = parser.parse_args()
    # Optional GPU dependencies live only in this separately selected interpreter.
    with redirect_stdout(sys.stderr):
        from lingbot_map2.models.gcr_stream import load_model  # type: ignore[import-not-found]
        import torch

        torch.set_num_threads(4)
        model = load_model(
            args.checkpoint,
            config=args.model_config,
            compile=False,
            backbone_bf16=True,
            max_frames=args.max_frames,
        )
    serve(model)


if __name__ == "__main__":
    main()
