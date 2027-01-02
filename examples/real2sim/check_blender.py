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

"""Check a USDZ in Blender's bundled OpenUSD, with no DimOS installation."""

from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import bpy  # type: ignore[import-not-found]  # Supplied by Blender.

source, result = (Path(a) for a in sys.argv[-2:])
bpy.ops.wm.read_factory_settings(use_empty=True)
status = bpy.ops.wm.usd_import(filepath=str(source.resolve()), import_guide=False)
scene = bpy.context.scene
imported = {
    obj.name: dict(
        type=obj.type,
        parent=obj.parent.name if obj.parent is not None else None,
        xyz=list(obj.matrix_world.translation),
        materials=[slot.name for slot in obj.material_slots],
    )
    for obj in scene.objects
}
offset = 0.125
before = {name: obj.matrix_world.translation.copy() for name, obj in scene.objects.items()}
scene.objects["Bottle"].location.x += offset
bpy.context.view_layer.update()
changes = {
    name: list(obj.matrix_world.translation - before[name])
    for name, obj in scene.objects.items()
    if (obj.matrix_world.translation - before[name]).length > 1e-6
}
record = dict(
    package_sha256=sha256(source.read_bytes()).hexdigest(),
    blender=bpy.app.version_string,
    status=sorted(status),
    objects=imported,
    counts=dict(Counter(o.type for o in scene.objects)),
    textures={i.name: list(i.size) for i in bpy.data.images if i.packed_file},
    offset_m=offset,
    changed=changes,
)
result.write_text(json.dumps(record, indent=2) + "\n")
print(record["counts"], record["textures"])
print("edit", list(changes))
assert status == {"FINISHED"}
assert len(record["textures"]) == 4
assert all(obj["materials"] for obj in imported.values() if obj["type"] == "MESH")
assert set(changes) == {"Bottle"} | {n for n, o in imported.items() if o["parent"] == "Bottle"}
assert "lower" not in imported and "base_contact" not in imported
assert abs(changes["lacquer"][0] - offset) < 1e-5
