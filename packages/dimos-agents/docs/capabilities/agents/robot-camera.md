# Give Claude Code, Codex and Gemini in Antigravity a robot camera and Python skills over MCP

Use a simulated Unitree Go2 camera to test a Python skill that finds a red box. Check the result against the picture, move the box and try again.

Start with a local Python client. Claude Code, Codex and Gemini in Google Antigravity can each run the same command in an approved local shell. The exercise needs no model API key, webcam, robot or running dimOS stack. Your coding agent may still need its own sign-in.

## Set up the camera

In an empty folder on an Apple Silicon Mac with macOS 15 or newer, use [uv](https://docs.astral.sh/uv/getting-started/installation/) to install the [dimOS release](/docs/installation/packages.md), MuJoCo and the official Python MCP SDK. The Go2 model archive is about 5.4 MB.

```sh skip
uv venv --python 3.12
source .venv/bin/activate
uv pip install 'dimos==0.0.16.post1' 'mujoco==3.10.0' 'mcp==1.30.0'
curl -q -fS --max-time 90 -o go2.tar.gz https://dimos-data.s3.us-east-2.amazonaws.com/f4a154d8be7ba9855c8292fde5e051dd.tar.gz &&
echo 'f4a154d8be7ba9855c8292fde5e051dda591a35d58a1d74b63484b8ef679575c  go2.tar.gz' | shasum -a 256 -c - &&
tar -xzf go2.tar.gz go2_sim
```

After `go2.tar.gz: OK` and extraction, save this as `camera_lab.py` beside `go2_sim`. The camera is mounted on the Go2 body. Both [skills](/packages/dimos-agents/docs/capabilities/agents/index.md#skills) use the same snapshot taken at startup.

```python skip
import asyncio
import base64
from dataclasses import dataclass
import os
from pathlib import Path
import sys
from uuid import uuid4

import httpx
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from mcp.server.fastmcp import FastMCP
from mcp.types import ImageContent, TextContent
import mujoco as mj
import numpy as np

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


@dataclass
class CameraLab:
    frame: Image

    @skill
    def front_camera(self) -> ImageContent:
        """Return the simulated Go2's startup snapshot."""
        return ImageContent(type="image", mimeType="image/jpeg", data=self.frame.to_base64())

    @skill
    def locate_red(self, threshold: int) -> str:
        """Find the mean column of red pixels above a red-channel threshold (0 to 255)."""
        if not 0 <= threshold <= 255:
            raise ValueError("Threshold must be between 0 and 255")
        r, g, b = self.frame.data.transpose(2, 0, 1)
        cols = np.where((r > threshold) & (g < 60) & (b < 60))[1]
        if not cols.size:
            return "No red pixels"
        return f"Red center x={cols.mean():.0f} pixels from the left"


def serve() -> None:
    lab = CameraLab(capture())
    name = f"go2-camera-{uuid4().hex}"
    server = FastMCP(name, host="127.0.0.1", port=PORT, stateless_http=True, json_response=True)
    server.add_tool(lab.front_camera, structured_output=False)
    server.add_tool(lab.locate_red, structured_output=False)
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
        if result.isError or not isinstance(result.content[0], TextContent):
            raise RuntimeError("Could not locate red pixels")
        print(result.content[0].text)
        photo = await session.call_tool("front_camera", {})
        if photo.isError or not isinstance(photo.content[0], ImageContent):
            raise RuntimeError("Expected an MCP image")
        block = photo.content[0]
        if block.mimeType != "image/jpeg":
            raise ValueError("Expected JPEG")
        jpeg = base64.b64decode(block.data, validate=True)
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
3. Open the new `front.jpg`. The red box should be on the right. Expect a center near x=245, past the midpoint of the 320-pixel image.

## Try it with your coding agent

With the server running, open the folder in a local session. If you changed ports, give the agent the same `CAMERA_PORT` setting. Try this prompt.

> Read camera_lab.py. Run `.venv/bin/python camera_lab.py` with my approval. Report both tool names and the red center. Open front.jpg if you can and check which side the box is on.

Python makes the MCP calls. Seeing the terminal output alone gives the agent no pixels. If it can't open images, inspect the JPEG yourself. A local agent may send tool results to its provider. Use only simulated images here.

A browser ChatGPT session can't connect directly to the Mac's loopback address. Use [Codex locally](https://developers.openai.com/codex/cli/) for this exercise.

### Optional direct MCP connection

If your host supports local Streamable HTTP, use the printed URL (default `http://127.0.0.1:9921/mcp`) after the Python check succeeds. Shell access requires no MCP configuration.

| Local client | Connection settings |
| --- | --- |
| [Claude Code](https://code.claude.com/docs/en/mcp) | Select HTTP transport with the printed URL. Check the connection in `/mcp`. |
| [Codex](https://developers.openai.com/codex/mcp/) | Use the Streamable HTTP server's `url` in MCP settings. |
| [Gemini in Antigravity](https://antigravity.google/docs/mcp/?tab=ide) | Use the MCP server URL field, `serverUrl` in JSON. |

Verify the endpoint and both tool names. Ask the host to call `locate_red` with integer `threshold` 100 and `front_camera` with no arguments. Check the tool calls and image in the host. Image display varies by client.

## Change one thing and retest

Stop the server with Ctrl+C. Ask the agent to change only `BOX_Y = -0.32` to `BOX_Y = 0.32`. Review the edit, restart the server and rerun the Python check. The new JPEG should put the box on the left, near x=74. Stop the server again when done.

Before any supervised hardware work, review the skill with the operator, test on approved recordings and follow [robot safety](/docs/platforms/safety/index.md) and [Go2 pre-flight checks](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md#pre-flight-checks). Keep motion disabled and physical camera data out of the agent. Red pixels tell you nothing about safe clearance.
