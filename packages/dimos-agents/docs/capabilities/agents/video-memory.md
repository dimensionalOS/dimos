# Videos-only memory

Build a searchable memory from a color camera stream, then ask the agent what the camera saw. The index stores frames and segment captions. It does not store pose, lidar, or depth.

`VideoMemoryLibraryConfig` is the single source for sampling rate, frame size, segment length, and lookup limits. The defaults sample at 2 fps with a long side of 768.

## Run paths

| Blueprint | Input | Notes |
| --- | --- | --- |
| `video-only-memory-agent` | An existing `color_image` stream | Pair it with a stack that already publishes color frames |
| `video-memory-from-recording` | A JPEG directory or a video file | Set `frames_dir` or `video_path` before start |
| `m20-video-memory-agent` | M20 front camera, decoded on the host | Needs the robot reachable. This run does not start the live graph |

Module flags go after the blueprint name. Environment variables use the module name in uppercase with double underscores.

Recording from a directory of JPEGs:

```bash skip
dimos run video-memory-from-recording \
  --videorecordingsource.frames-dir /path/to/frames
```

Recording from a video file:

```bash skip
dimos run video-memory-from-recording \
  --videorecordingsource.video-path /path/to/clip.mp4
```

The same settings as environment variables:

```bash skip
VIDEORECORDINGSOURCE__FRAMES_DIR=/path/to/frames \
  dimos run video-memory-from-recording
```

A live color stream that another blueprint already publishes:

```bash skip
dimos run video-only-memory-agent
```

Host memory on a reachable M20:

```bash skip
dimos run m20-video-memory-agent --robot-ip <robot-ip>
```

`VideoRecordingSource.start()` fails if neither path is set, if the path is missing, or if a frame directory contains no JPEG files. A JPEG directory is read in filename order, and each file is stamped one sampling interval after the previous file. The source waits until `VideoMemoryBuilder` is subscribed, then publishes the frames and signals the end of the recording so the last segment is indexed.

If a run stops before `finish()`, the next start restores the stored frames and indexes any frames that were not yet in a segment.

Ask through the running agent:

```bash skip
dimos agent-send "what was on the table?"
```

The agent uses `search_memory`, `look_frames`, and `retrieve_and_look`. Lookup fuses keyword rank, text-vector rank, and image-vector rank, then returns frames.

## Embeddings and captions

Default captions are local timestamps. A captioner can be injected. Paid caption APIs are not called.

`embed_backend` is `auto`, `local`, or `hash`:

- `auto` loads the configured local models when the weights are already on disk, and otherwise falls back to hash vectors.
- `local` requires those weights and does not download them.
- `hash` uses deterministic vectors and needs no model files.

Local vectors need the `graph` extra (`torch` and `transformers`) and the models named in the library config: `Qwen/Qwen3-Embedding-0.6B` and `google/siglip-base-patch16-224`. Set the backend on the builder:

```bash skip
dimos run video-memory-from-recording \
  --videorecordingsource.video-path /path/to/clip.mp4 \
  --videomemorybuilder.embed-backend hash
```

Persisted memory lives under the DimOS state directory unless `--videomemorybuilder.memory-dir` is set.
