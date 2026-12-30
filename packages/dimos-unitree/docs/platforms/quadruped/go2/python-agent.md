# Control a simulated Unitree Go2 from your own Python agent

Walk a simulated Go2 about one meter, measure how far it went and ask a local vision model to describe the view from its front camera.

Your agent offers one tool, `walk_and_look()`. The model can request it once. Python controls speed, steering and stopping. The [dimOS legged simulator](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/dimos/simulation/go2_legged/robot.py) runs in this process with the Go2 body and walking policy. The release's [general MuJoCo connection](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/dimos/simulation/mujoco/model.py) uses a Go1 stand-in. This script has no connection to other stacks or physical robots.

## Prepare the simulator and model

Start in an empty folder on an Apple Silicon Mac with macOS 15 or newer and [uv](https://docs.astral.sh/uv/getting-started/installation/). Use Python 3.12 and the [single-package release](/docs/installation/packages.md). The Go2 meshes and walking policy add about 5.4 MB to the download.

```sh skip
uv venv --python 3.12
source .venv/bin/activate
uv pip install 'dimos==0.0.16.post1' 'mujoco==3.10.0' 'onnxruntime==1.24.1' 'ollama==0.6.5'
curl -q -fS --max-time 90 -o go2.tar.gz https://dimos-data.s3.us-east-2.amazonaws.com/f4a154d8be7ba9855c8292fde5e051dd.tar.gz &&
echo 'f4a154d8be7ba9855c8292fde5e051dda591a35d58a1d74b63484b8ef679575c  go2.tar.gz' | shasum -a 256 -c - &&
tar -xzf go2.tar.gz go2_sim
```

Check for `go2.tar.gz: OK` and the extracted `go2_sim` folder. Install and open [Ollama](https://ollama.com/download) on this Mac. The script uses `http://127.0.0.1:11434` by default. For a different local port, set `OLLAMA_HOST` in this terminal, for example `export OLLAMA_HOST=http://127.0.0.1:11435`.

Run `ollama list`. If `qwen3-vl:8b` is already there, skip the download. Otherwise run `ollama pull qwen3-vl:8b` once (about 6 GB). No cloud API key is required.

## Give the agent one tool

Save this as `agent.py` beside `go2_sim`. The camera points along the robot's forward axis (+X) and moves with its body. Two shapes in the scene let you check the model's answer.

```python skip
import os
from pathlib import Path
import re
from time import monotonic

import mujoco as mj
import numpy as np
from ollama import Client

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.simulation.go2_legged.policy import OnnxGo2Policy
from dimos.simulation.go2_legged.robot import LeggedGo2, apply_fitted_physics


def simulation() -> LeggedGo2:
    assets = Path("go2_sim")
    spec = mj.MjSpec.from_file(str(assets / "unitree_go2/go2.xml"))
    if spec.modelname != "go2":
        raise ValueError("Expected the Go2 model")
    world = spec.worldbody
    box = mj.mjtGeom.mjGEOM_BOX
    world.add_geom(type=box, pos=[0, 0, -0.1], size=[5, 5, 0.1])
    world.add_geom(type=box, pos=[4, 0, 1.5], size=[0.1, 4, 1.5])
    world.add_geom(type=box, pos=[2.45, 0.52, 0.24], size=[0.24] * 3, rgba=[1, 0, 0, 1])
    world.add_geom(
        type=mj.mjtGeom.mjGEOM_SPHERE, pos=[2.4, -0.21, 0.17],
        size=[0.17, 0, 0], rgba=[0, 0.1, 1, 1],
    )
    world.add_light(pos=[1, 0, 2], dir=[0.4, 0, -1])
    spec.body("base").add_camera(
        name="front", pos=[0.34, 0, 0.06], xyaxes=[0, -1, 0, 0, 0, 1], fovy=60,
    )
    model = spec.compile()
    apply_fitted_physics(model)
    policy = OnnxGo2Policy(assets / "go2_policy/policy.onnx")
    dog = LeggedGo2(model, mj.MjData(model), policy)
    dog.reset(0, 0, 0, 0)
    return dog


def walk_and_look() -> str:
    """Walk the simulated Go2 forward about one meter, stop and save one front view."""
    dog = simulation()
    start = dog.base_pose()[0]
    deadline = monotonic() + 10
    try:
        for _ in range(round(6 / dog.dt)):
            if monotonic() >= deadline or not dog.upright() > 0.9:
                raise RuntimeError("Time or tilt limit")
            dx, dy, _ = dog.base_pose()[0] - start
            # Exit the loop with a 5 cm margin. The finally block sends 30 zero-velocity commands.
            if dx >= 0.95:
                break
            turn = np.clip(-4 * dog.yaw() - 1.5 * dy, -0.4, 0.4)
            dog.tick(np.array([0.4, 0, turn]))
        else:
            raise TimeoutError("Target not reached")
    finally:
        speeds = []
        for _ in range(30):
            dog.tick(np.zeros(3))
            speeds.append(np.linalg.norm(dog.base_velocity()[0]))

    mj.mj_forward(dog.model, dog.data)
    dx, dy, _ = dog.base_pose()[0] - start
    print(f"Forward {dx:.3f} m, lateral {dy:.3f} m, final speed {speeds[-1]:.3f} m/s")
    if not (0.9 <= dx <= 1.1 and abs(dy) < 0.15 and dog.upright() > 0.9):
        raise RuntimeError("Walk outside tolerance")
    if not all(speed < 0.05 for speed in speeds[-5:]):
        raise RuntimeError("Still moving")
    with mj.Renderer(dog.model, height=240, width=320) as camera:
        camera.update_scene(dog.data, camera="front")
        frame = Image.from_numpy(camera.render(), format=ImageFormat.RGB)
        if not frame.save("after.png"):
            raise OSError("Could not save after.png")
    return "after.png"


def main() -> None:
    host = os.environ.get("OLLAMA_HOST", "http://127.0.0.1:11434")
    if not re.fullmatch(r"http://127\.0\.0\.1:[0-9]{1,5}", host):
        raise ValueError("Use http://127.0.0.1:PORT for OLLAMA_HOST")
    model = "qwen3-vl:8b"
    options = {"temperature": 0, "num_predict": 256}
    with Client(host=host, timeout=90, trust_env=False, follow_redirects=False) as client:
        reply = client.chat(
            model, tools=[walk_and_look], options=options, think=False,
            messages=[{"role": "user", "content": "Use the tool once to walk a meter and look."}],
        )
        calls = reply.message.tool_calls or []
        if len(calls) != 1 or calls[0].function.name != "walk_and_look" or calls[0].function.arguments:
            raise RuntimeError("Expected one walk_and_look() call. No walk started.")
        print("Calling walk_and_look()")
        path = Path(walk_and_look())
        answer = client.chat(
            model, options=options, think=False,
            messages=[{
                "role": "user", "images": [path.read_bytes()],
                "content": "Describe the shapes and colors from left to right in one sentence.",
            }],
        )
        if not answer.message.content:
            raise RuntimeError("No caption. Inspect after.png.")
        print(path, answer.message.content)


if __name__ == "__main__":
    main()
```

Run `python agent.py`. Each tick advances the simulation by 20 ms. The tool requests 0.4 m/s and corrects for heading and sideways drift. It checks tilt and a ten-second wall-clock deadline between ticks and allows at most six simulated seconds of walking. Even on a timeout it commands zero velocity for 30 ticks. Physics stops when the script stops stepping.

## Check the walk and the picture

- Look for 0.9–1.1 m forward and less than 0.15 m sideways. The last five linear speed readings must all be below 0.05 m/s before the camera fires.
- Open the new `after.png`. You should see a red box on the left and a blue ball on the right. The second model request gets those pixels and a question, with no tools. Compare the caption to the image. The model can misidentify objects or guess what's outside the frame.

If the first request fails, check Ollama and the model name. To test just the walk and camera, run `python -c 'from agent import walk_and_look; print(walk_and_look())'`. Each run starts a fresh simulation. A failed run can leave an older image in place.

## How does this relate to hardware?

[Go2 setup](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md#requirements) documents WebRTC for Go2 Air and Pro on stock firmware 1.1.7+ with no jailbreak. The Go2 EDU has a separate [Unitree SDK](https://github.com/unitreerobotics/unitree_sdk2_python) path. This example tests neither and has no obstacle avoidance. Keep it in simulation.
