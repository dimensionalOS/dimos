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

"""``dimos agent`` for the OpenYAM cell: its own gateway, on Gemini 4 Hydrogen through Vertex AI.

Start the cell first (``dimos run openyam-harness --can-port can0``, or with ``--simulation``
for a mock arm). Then::

    python experimental/openyam_cell/agent.py task "Look at the table and tell me what is on it."
    python experimental/openyam_cell/agent.py tui --conversation 3     # keep talking in a terminal
    python experimental/openyam_cell/agent.py conversations            # any other dimos agent command

``task`` opens a ``robot-use`` conversation whose first message is the cell's description, the
pictures every camera takes now and the task, as the RoboDojo runner's opening is.

The gateway keeps its own directories under ``~/.local/state/dimos/openyam-agent`` so it never
mixes with another gateway on this machine. The model is pi-ai's ``google-vertex`` provider,
with Gemini 4 Hydrogen added by RoboDojo's ``models.json``; it authenticates with the Vertex
service-account file in ``GOOGLE_APPLICATION_CREDENTIALS`` (or ``--credentials``).
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

import cv2

from dimos.agents.mcp.constants import DEFAULT_MCP_PORT
from dimos.agents.robot_use.client import RobotUseClient, find_robot_use
from dimos.porcelain.dimos import Dimos
from experimental.robodojo.run_harness_episode import PROFILE_ID, agent_env, write_agent_config

CHECKOUT = Path(__file__).resolve().parents[2]
DIMOS = CHECKOUT / ".venv" / "bin" / "dimos"
MODELS_JSON = CHECKOUT / "experimental" / "robodojo" / "models.json"
HOME = Path.home() / ".local" / "state" / "dimos" / "openyam-agent"
DEFAULT_CREDENTIALS = Path.home() / ".config" / "robodojo-runpod" / "vertex-sa.json"
#: Where this machine keeps Node.js when it is not on PATH (``dimos agent`` needs 24 or 26).
LOCAL_NODE = Path.home() / ".local" / "opt" / "node" / "bin"


def _parse(argv: list[str]) -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--model", default="gemini-4-hydrogen", help="Vertex model id")
    parser.add_argument("--thinking", default="high", help="Thinking level")
    parser.add_argument("--location", default="global", help="Vertex location")
    parser.add_argument(
        "--credentials", type=Path, default=None, help="Vertex service-account file"
    )
    parser.add_argument(
        "--mcp-port", type=int, default=DEFAULT_MCP_PORT, help="The cell's McpServer port"
    )
    parser.add_argument("command", help="task, tui, or any dimos agent command")
    return parser.parse_known_args(argv)


def _credentials(args: argparse.Namespace) -> Path:
    given = (
        args.credentials or os.environ.get("GOOGLE_APPLICATION_CREDENTIALS") or DEFAULT_CREDENTIALS
    )
    path = Path(given).expanduser().resolve()
    if not path.is_file():
        sys.exit(
            f"No Vertex credentials at {path}; give --credentials or set GOOGLE_APPLICATION_CREDENTIALS"
        )
    return path


def gateway_env(args: argparse.Namespace) -> dict[str, str]:
    """The gateway's environment: its own directories, the cell's McpServer, Vertex."""
    dirs = {name: HOME / name for name in ("config", "data", "state", "cache", "runtime")}
    for path in dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    dirs["runtime"].chmod(0o700)
    write_agent_config(
        dirs["config"],
        {"provider": "google-vertex", "modelId": args.model},
        args.thinking,
        json.loads(MODELS_JSON.read_text()),
        workspace=CHECKOUT,
    )
    credentials = _credentials(args)
    path = os.environ.get("PATH", "")
    if shutil.which("node") is None and (LOCAL_NODE / "node").is_file():
        path = f"{LOCAL_NODE}{os.pathsep}{path}"
    return {
        **os.environ,
        "PATH": path,
        **agent_env(
            config=dirs["config"],
            data=dirs["data"],
            state=dirs["state"],
            cache=dirs["cache"],
            runtime=dirs["runtime"],
            mcp_host="127.0.0.1",
            mcp_port=args.mcp_port,
        ),
        "GOOGLE_APPLICATION_CREDENTIALS": str(credentials),
        "GOOGLE_CLOUD_PROJECT": json.loads(credentials.read_text())["project_id"],
        "GOOGLE_CLOUD_LOCATION": args.location,
    }


def opening(task: str, pictures_dir: Path) -> tuple[str, list[Path]]:
    """The first message: the cell's description, the task, and the pictures every camera
    takes now (written to ``pictures_dir``)."""
    client = RobotUseClient(lambda: find_robot_use(Dimos.connect()))
    client.call("look", "all")
    paths = []
    for index, (label, image) in enumerate(client.pictures()):
        path = pictures_dir / f"{index:02d}_{label.replace('/', '_')}.jpg"
        cv2.imwrite(
            str(path), cv2.cvtColor(image, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90]
        )
        paths.append(path)
    text = f"# This robot\n{client.description().strip()}\n\n# Task\n{task}"
    return text, paths


def main(argv: list[str]) -> None:
    args, rest = _parse(argv)
    env = gateway_env(args)
    if args.command == "task":
        if not rest:
            sys.exit('usage: agent.py task "what to do"')
        pictures_dir = Path(tempfile.mkdtemp(prefix="openyam-opening-"))
        text, pictures = opening(" ".join(rest), pictures_dir)
        command = [str(DIMOS), "agent", "run", "--profile", PROFILE_ID]
        for picture in pictures:
            command += ["--image", str(picture)]
        command += ["--", text]
    elif args.command == "tui":
        command = [str(DIMOS), "agent", *rest]
    else:
        command = [str(DIMOS), "agent", args.command, *rest]
    os.chdir(CHECKOUT)
    os.execvpe(command[0], command, env)


if __name__ == "__main__":
    main(sys.argv[1:])
