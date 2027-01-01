# Copyright 2026-2027 Dimensional Inc.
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

"""`dimos map` voxel-map commands; the implementations live in dimos.mapping.cli.

dimos-unitree adds `global`, `replay` and `replay-marker`, the commands that read a Go2's streams.
"""

import typer

from dimos.mapping.cli.pose_fill import main as _map_pose_fill_main
from dimos.mapping.cli.rename import main as _map_rename_main
from dimos.mapping.cli.view import main as _map_view_main

app = typer.Typer(help="Voxel-map tools over recorded sqlite datasets")
app.command("rename")(_map_rename_main)
app.command("pose-fill")(_map_pose_fill_main)
app.command("view")(_map_view_main)
