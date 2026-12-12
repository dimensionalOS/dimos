# 7. Agents and perception

Needs the installed image of [6.1](06_installation.md#61-install-on-a-fresh-machine). Check 7.5 needs the recordings of [2.0](02_replay-and-simulation.md#20-supplying-recordings). The LLM agent itself is tested in [chapter 11](11_online.md), which needs the network.

## 7.a The shipped models run offline

Not in the release plan. Time: 2 minutes.

The image holds two Hugging Face models: Whisper `base` for speech to text and D-FINE for object detection. Both must load with the network cut, the way DimOS asks for them, and D-FINE must find the people in the photo that the image ships.

```bash
# vm
cd ~/work
dimos bundle-exec python3 - 2> /dev/null <<'PY'
import numpy as np
from faster_whisper import WhisperModel

from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.detectors.dfine import DFineDetector
from dimos.utils.data import get_data

model = WhisperModel("base", device="cpu", compute_type="int8")
segments, _ = model.transcribe(np.zeros(16000 * 2, dtype=np.float32))
list(segments)
print("whisper ran")

photo = Image.from_file(str(get_data("cafe-smol.jpg")))
names = sorted(d.name for d in DFineDetector().process_image(photo).detections)
print("detections", len(names), "person" in names, "chair" in names)
PY
echo "python exit=$?"
```

Wait up to 180 s. It took 18 s.

Pass:

- `whisper ran`.
- `detections` with a number of at least 3, then `True True`. The baseline is 11 detections.
- `python exit=0`.

Known issues: none.

## 7.5 Object detection in replay

From release check 7.5. Time: about 3 minutes. Needs `go2_short.db` from 2.0.

It proves that the D-FINE model of the image loads without network and finds objects in the recorded camera images, on the CPU. The viewer is off and the recording loops, so the count does not depend on how fast the stack starts.

1. Start the detection blueprint. Loading the model is most of the start.

   ```bash
   # vm
   cd ~/work
   export DIMOS_DATA_DIR=~/dimos-data
   dimos --replay --viewer none run unitree-go2-detection --daemon --go2connection.replay-loop true > start.log 2>&1; echo "exit=$?"
   ```

   Wait up to 180 s. It took 15 to 56 s.

2. Count the crops of the first detection for 60 s, one loop of the recording, and the detection lists for 20 s.

   ```bash
   # vm
   cd ~/work
   timeout -s INT 60 dimos topic echo /detector3d/image/0 > detected.txt 2>&1
   echo "images=$(grep -c '^Image(shape=' detected.txt)"
   timeout -s INT 20 dimos topic echo /detector3d/detections > detections.txt 2>&1
   echo "lists=$(grep -c '^Detection2DArray(' detections.txt)"
   ```

   Wait up to 150 s. It took 81 to 82 s.

3. Read the log.

   ```bash
   # vm
   cd ~/work
   dimos log --all > log.txt 2>&1
   echo "started=$(grep -cE "Replay started +source=go2_short .*loop=True" log.txt)"
   echo "errors=$(grep -c "Traceback" log.txt)"
   ```

   Wait up to 60 s.

Pass:

- Step 1 prints `exit=0`.
- Step 2 prints `images=N` with N of 5 or more and `lists=N` with N of 3 or more.
- Step 3 prints `started=1` and `errors=0`.

The counts were 23 to 28 for `images` and 11 to 13 for `lists`.

Known issues:

- On the baseline image, the first point cloud (then `/detected_pointcloud_0`, now `/detector3d/pointcloud/0`) received no messages in 60 s on the VM. On a host with a GPU it had 113 messages in 40 s. On the CPU the detector gives one list every 1.5 to 2 s. The check does not read this topic.

Cleanup:

```bash
# vm
dimos stop
```

## 7.7 AprilTag sheet

From release check 7.7, the first command only. Time: 1 minute.

`dimos apriltag` writes a printable PDF.

1. Generate one tag.

   ```bash
   # vm
   mkdir -p ~/work/cli && cd ~/work/cli
   rm -f apriltags.pdf
   dimos apriltag --ids 0 --size-mm 100 --out apriltags.pdf > apriltag.txt 2>&1; echo "apriltag exit=$?"
   grep -c "Wrote 1 tag(s) to apriltags.pdf" apriltag.txt
   head -c 5 apriltags.pdf; echo
   stat -c %s apriltags.pdf
   ```

   Wait up to 60 s. It took 3 s.

Pass:

- It prints `apriltag exit=0`, then `1`, then `%PDF-`, then a size above 1000 (2231 on image 0.0.16).

## 7.8 Agent evals

From release check 7.8, the first command only. Time: 1 minute.

`dimos evals list` finds the eval suites of the image.

1. List the suites.

   ```bash
   # vm
   mkdir -p ~/work/cli && cd ~/work/cli
   dimos evals list > evals.txt 2>&1; echo "evals exit=$?"
   wc -l < evals.txt
   grep -c "^dimos\.evals\.suites\." evals.txt
   grep -cx "dimos.evals.suites.examples" evals.txt
   ```

   Wait up to 60 s. It took 3 s.

Pass:

- It prints `evals exit=0`, then the same number twice, 10 or more (16 on image 0.0.16), then `1`.

## Left out

- **7.1 Local LLM backends and request tracing.** Ollama is not in the image, and the local Hugging Face model needs a GPU and a download. The request tracing with a provider is in [11.1](11_online.md).
- **7.2 Tool streams and capability conflicts.** The result depends on how the LLM words three tool calls.
- **7.3 Point navigation RPC.** Needs Habitat, which is not in the image. The same planner calls, `go_to` and `stop_navigation`, are in [8.1](08_navigation.md).
- **7.4 TypeSafe navigation agent.** Needs Habitat, a TypeSafe API key and network.
- **7.6 Perception localize.** Needs a CUDA GPU. The SigLIP and OWLv2 models are not in the image.
- **7.7, `dimos cameracalibrate` and `desk-marker-tf`.** They need a webcam and a printed board.
- **7.8, `dimos evals run`.** The examples suite needs the `go2_short` recording and one LLM call per case. The `dimsim_house` suite needs DimSim, which is not in the image.
- **7.9 VQA dataset generation.** Needs a CUDA GPU.
- **7.10 xArm6 WorldBelief.** Needs the `yolo` extra. Ultralytics is not in the image.
- **7.11 Depth2DepthCloud.** Needs a Go2 with a Jetson.
