# Give Claude Code, Codex and Gemini in Antigravity a robot camera and Python skills over MCP

Use a simulated Unitree Go2 camera to test a Python skill that finds a red box. Check the result against the picture, move the box and try again.

Start with a local Python client. Claude Code, Codex and Gemini in Google Antigravity can each run the same command in an approved local shell. The exercise needs no model API key, webcam, robot or running dimOS stack. Your coding agent may still need its own sign-in.

## Set up the camera

In an empty folder on an Apple Silicon Mac with macOS 15 or newer, use [uv](https://docs.astral.sh/uv/getting-started/installation/) to install the [dimOS release](/docs/installation/packages.md), MuJoCo and the official Python MCP SDK. The Go2 model archive is about 5.4 MB.

Use a fresh virtual environment for this standalone script, separate from the dimOS workspace.

```sh skip
uv venv --python 3.12
source .venv/bin/activate
uv pip install 'dimos==0.0.16.post1' 'mujoco==3.10.0' 'mcp==1.30.0' 'Pillow==13.0.0'
curl -q -fS --max-time 90 -o go2.tar.gz https://dimos-data.s3.us-east-2.amazonaws.com/f4a154d8be7ba9855c8292fde5e051dd.tar.gz &&
echo 'f4a154d8be7ba9855c8292fde5e051dda591a35d58a1d74b63484b8ef679575c  go2.tar.gz' | shasum -a 256 -c - &&
tar -xzf go2.tar.gz go2_sim
```

After `go2.tar.gz: OK` and extraction, save this as `camera_lab.py` beside `go2_sim`. The camera is mounted on the Go2 body. Both [skills](/packages/dimos-agents/docs/capabilities/agents/index.md#skills) use the same snapshot taken at startup.

```python skip
import asyncio
import base64
from dataclasses import dataclass
from io import BytesIO
import os
from pathlib import Path
import sys
from uuid import uuid4

import httpx
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from mcp.server.fastmcp import FastMCP
from mcp.types import ImageContent
import mujoco as mj
import numpy as np
from PIL import Image as PILImage

from dimos.agents.annotation import skill
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

PORT = int(os.getenv("CAMERA_PORT", "9921"))
RUN = Path("camera-run.txt")
BOX_Y = -0.32


def capture() -> Image:
    spec = mj.MjSpec.from_file("go2_sim/unitree_go2/go2.xml")
    spec.body("base").add_camera(
        name="front", pos=[0.34, 0, 0.06], xyaxes=[0, -1, 0, 0, 0, 1],
    )
    world = spec.worldbody
    world.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[4, 4, 0.1])
    world.add_geom(
        type=mj.mjtGeom.mjGEOM_BOX, pos=[1.6, BOX_Y, 0.28],
        size=[0.18, 0.18, 0.28], rgba=[1, 0, 0, 1],
    )
    world.add_light(pos=[0, 0, 2])
    model = spec.compile()
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("home").id)
    mj.mj_forward(model, data)
    with mj.Renderer(model, height=240, width=320) as camera:
        camera.update_scene(data, camera="front")
        return Image.from_numpy(camera.render(), format=ImageFormat.RGB)


def red_center(rgb: np.ndarray, threshold: int) -> float | None:
    r, g, b = rgb.transpose(2, 0, 1)
    red = (r > threshold) & (r > g) & (r > b) & (g < 60) & (b < 60)
    cols = np.where(red)[1]
    return float(cols.mean()) if cols.size else None


@dataclass
class CameraLab:
    frame: Image

    @skill
    def front_camera(self) -> ImageContent:
        """Return the simulated Go2's startup snapshot."""
        return ImageContent(type="image", mimeType="image/jpeg", data=self.frame.to_base64())

    @skill
    def locate_red(self, threshold: int) -> dict[str, float | None]:
        """Return the mean red pixel column x or null. Use a red-channel threshold from 0 to 255."""
        if not 0 <= threshold <= 255:
            raise ValueError("Threshold must be between 0 and 255")
        return {"x": red_center(self.frame.data, threshold)}


def serve() -> None:
    lab = CameraLab(capture())
    name = f"go2-camera-{uuid4().hex}"
    server = FastMCP(name, host="127.0.0.1", port=PORT, stateless_http=True, json_response=True)
    server.add_tool(lab.front_camera, structured_output=False)
    server.add_tool(lab.locate_red)
    RUN.write_text(name)
    print(name, f"http://127.0.0.1:{PORT}/mcp", flush=True)
    try:
        server.run(transport="streamable-http")
    except KeyboardInterrupt:
        print("Camera server stopped")


async def check() -> None:
    expected = RUN.read_text()
    url = f"http://127.0.0.1:{PORT}/mcp"
    async with (
        asyncio.timeout(20),
        httpx.AsyncClient(trust_env=False) as http,
        streamable_http_client(url, http_client=http) as (read, write, _),
        ClientSession(read, write) as session,
    ):
        info = await session.initialize()
        if info.serverInfo.name != expected:
            raise RuntimeError("Wrong camera server")
        names = {tool.name for tool in (await session.list_tools()).tools}
        print(expected, sorted(names))
        if names != {"front_camera", "locate_red"}:
            raise RuntimeError("Unexpected tools")
        result = await session.call_tool("locate_red", {"threshold": 100})
        if result.isError or not result.structuredContent:
            raise RuntimeError("Could not locate red pixels")
        x = result.structuredContent.get("x")
        if x is None:
            raise RuntimeError("No red pixels")
        if (BOX_Y < 0 and x <= 160) or (BOX_Y > 0 and x >= 160):
            raise RuntimeError("Red box on the wrong side")
        photo = await session.call_tool("front_camera", {})
        if photo.isError or not isinstance(photo.content[0], ImageContent):
            raise RuntimeError("Expected an MCP image")
        block = photo.content[0]
        if block.mimeType != "image/jpeg":
            raise ValueError("Expected JPEG")
        jpeg = base64.b64decode(block.data, validate=True)
        rgb = np.asarray(PILImage.open(BytesIO(jpeg), formats=("JPEG",)).convert("RGB"))
        jpeg_x = red_center(rgb, 100)
        if jpeg_x is None or (jpeg_x > 160) != (x > 160):
            raise RuntimeError("JPEG does not show the red box on the expected side")
        print(f"Red center x={x:.0f} pixels from the left")
        Path("front.jpg").write_bytes(jpeg)
        print(block.type, block.mimeType, len(jpeg), "bytes saved to front.jpg")


if __name__ == "__main__":
    if sys.argv[1:] == ["serve"]:
        serve()
    else:
        asyncio.run(check())
```

The SDK's `FastMCP` registers just these two dimOS `@skill` methods. There is no discovery, motion tool or message bus. The release's [Image.agent_encode()](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/dimos/msgs/sensor_msgs/Image.py) produces `image_url`, which fails strict MCP validation. Here `front_camera` returns a standard [MCP image block](https://modelcontextprotocol.io/specification/2025-11-25/server/tools) with the JPEG data and MIME type.

## Run the check

Use two terminals in the same folder. For concurrent readers, use a separate folder and port per reader. To change the default port (9921), run the same line in **both** terminals, for example `export CAMERA_PORT=9922`.

1. In the activated terminal, run `python camera_lab.py serve`. Wait for the server to finish starting on `127.0.0.1`. If the port is busy, choose another. Keep this unauthenticated server on a trusted Mac. Never forward the port.
2. In the second terminal, run `.venv/bin/python camera_lab.py`. The client matches the server name against `camera-run.txt` and checks the tool list before calling either skill. This catches mix-ups between runs. It provides no authentication.
3. Open the new `front.jpg`. The red box should be on the right. Expect a center near x=245, past the midpoint of the 320-pixel image. The check decodes the whole JPEG with Pillow and confirms that its red center is on the expected side before saving it, so if you don't see `bytes saved to front.jpg` in the terminal, the file may be left over from an earlier run.

## Try it with your coding agent

With the server running, open the folder in a local session. If you changed ports, give the agent the same `CAMERA_PORT` setting. Try this prompt.

> Read camera_lab.py. Run `.venv/bin/python camera_lab.py` with my approval. Report both tool names and the red center. Open front.jpg if you can and check which side the box is on.

Python makes the MCP calls. Seeing the terminal output alone gives the agent no pixels. If it can't open images, inspect the JPEG yourself. A local agent may send tool results to its provider. Use only simulated images here.

A browser ChatGPT session can't connect directly to the Mac's loopback address. Use [Codex locally](https://developers.openai.com/codex/cli/) for this exercise.

### Optional direct MCP connection

In tests on an Apple Silicon Mac, the three terminal apps below called both camera tools directly, and each app's model saw the simulated image. Use one you are already signed in to, or skip this section. The Python check needs no MCP setup.

After the Python check passes, leave the server running and open a new terminal. If the server printed a different port, replace `9921` with it in your app's block first. Each block creates a new folder for that app's settings and stops if the folder already exists. It leaves the server folder and your global MCP settings alone. To reopen the app later, `cd` to its folder and run only the last line.

The test folders were already trusted, so your app may ask for approvals first. Review each request and approve only the new folder, the local `go2lab` server and its two tools.

**[Claude Code](https://code.claude.com/docs/en/mcp)**: tested with version 2.1.358 and Fable 5.2 Max. The model saw the image. The test already had `go2lab` enabled. If asked about MCP servers, review the entry and enable only `go2lab`, then check it in `/mcp`.

```sh skip
mkdir ~/go2lab-claude && cd ~/go2lab-claude &&
printf '%s\n' '{"mcpServers":{"go2lab":{"type":"http","url":"http://127.0.0.1:9921/mcp"}}}' > .mcp.json &&
claude
```

**[Codex CLI](https://developers.openai.com/codex/mcp/)**: tested with version 0.180.0 and GPT-6.3 Astra Ultra. The model saw the image, which Codex passed on through its built-in image helper.

```sh skip
mkdir ~/go2lab-codex && cd ~/go2lab-codex && mkdir .codex &&
printf '%s\n' '[mcp_servers.go2lab]' 'url = "http://127.0.0.1:9921/mcp"' > .codex/config.toml &&
codex
```

**[Antigravity CLI](https://antigravity.google/docs/mcp/?tab=cli)**: tested with version 1.6.6 and Gemini Neon XHigh. The model saw the image.

```sh skip
mkdir ~/go2lab-agy && cd ~/go2lab-agy && mkdir .agents &&
printf '%s\n' '{"mcpServers":{"go2lab":{"serverUrl":"http://127.0.0.1:9921/mcp"}}}' > .agents/mcp_config.json &&
agy
```

Send this first, without hints about what to expect:

> Call only the `front_camera` tool from the `go2lab` MCP server, with no arguments. Do not use the shell or read any files. Which side of the image is the main object on, and what else is visible?

Wait for the answer, then send this separately:

> Call `locate_red` from `go2lab` with `threshold` set to the integer 100. What is x?

All three models named the side before they had a number:

| Box position | What the models saw | `locate_red` |
| --- | --- | --- |
| Original | Tall red box on the right, with a narrow shaded side on its left edge | x near 245 |
| After the next section's change | Tall red box on the left, with a narrow shaded side on its right edge | x near 74 |

Both images also had a black background and dark gray floor, with no second object. The number gives only a position, so the shading and floor show that the model used the image itself.

For the second row, make the next section's edit outside this session so the model gets no hint. Restart the server on the same port, then send both messages again in the same session.

You may not see a preview in the terminal, even when the model sees the image. If your app does not connect or describe the image, use the Python check. Keep the server on `127.0.0.1` and do not forward its port. The app may send tool results, including these simulated images, to its model provider. The tests did not cover a live camera or robot.

## Change one thing and retest

Stop the server with Ctrl+C. Ask the agent to change only `BOX_Y = -0.32` to `BOX_Y = 0.32`. Review the edit, restart the server and rerun the Python check. The new JPEG should put the box on the left, near x=74. Stop the server again when done.

Before any supervised hardware work, review the skill with the operator, test on approved recordings and follow [robot safety](/docs/platforms/safety/index.md) and [Go2 pre-flight checks](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md#pre-flight-checks). Keep motion disabled and physical camera data out of the agent. Red pixels tell you nothing about safe clearance.
