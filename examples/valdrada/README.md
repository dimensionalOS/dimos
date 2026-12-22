# A Sim2 rover on Valdrada's Manhattan streets

Drive a four-wheel USD rover along **West 125th Street in Harlem** (about 229 m)
or through **Times Square** (144 m). The Harlem route passes street stalls and
crosses a 512 m source tile boundary. The Times Square route crosses from plaza
paving onto asphalt and back. Both runs exercise repeated MuJoCo collision
window changes. The physics runs headlessly on CPU.

## Install

Start in this DiMOS checkout on Linux x86-64 with Git, uv, Node.js 24 and npm.
Use one shell for the commands below. Set `WORK` to a new directory outside the
repository on a disk with room for the four asset banks (about 10 GB) and their
staging copy, plus the development environments.

```bash
export DIMOS="$PWD"
export WORK="$HOME/valdrada-demo"
export VALDRADA="$WORK/valdrada"
export WORLD="$WORK/p1"
mkdir -p "$WORK"

uv sync --python 3.12 --extra sim --extra control
source .venv/bin/activate
python -c 'from dimos.msgs.raw.world_msgs.WorldState import WorldState'

git clone https://github.com/mkturkcan/valdrada.git "$VALDRADA"
git -C "$VALDRADA" checkout --detach 30009f588ae152f3e193cea253b10b42450b7a00
(cd "$VALDRADA" && npm ci --ignore-scripts)
(cd "$VALDRADA/client" && npm ci --ignore-scripts)
```

The editable DiMOS install generates the LCM Python classes. If reusing an
environment with missing or stale classes, run
`python dimos/messages/generate_python.py dimos/msgs/raw` from the DiMOS root.

## Fetch the city and prepare ground collision

Use the [Valdrada v0.7.1 dataset](https://huggingface.co/datasets/mehmetkeremturkcan/valdrada/tree/v0.7.1).
The `data` bank supplies the P1 elevation and road grade files. Merge its
contents into the existing public directory so the paths resolve under
`client/public/data/`.

```bash
uvx --from huggingface_hub hf download mehmetkeremturkcan/valdrada \
    --repo-type dataset --revision v0.7.1 --local-dir "$WORK/banks" \
    --include 'Content/tiles/*' --include 'Content/models/*' \
    --include 'Content/textures/*' --include 'Content/data/*'
cp -a "$WORK/banks/Content/." "$VALDRADA/client/public/"

cd "$DIMOS"
node examples/valdrada/prepare_terrain.mjs "$VALDRADA" "$WORLD" 3_-6 4_-6 -3_5
```

The converter runs Valdrada's terrain and street placement code and writes
three CTL1 files under `$WORLD/tiles/`. It refuses to overwrite a tile. Reuse
the prepared world across runs, or choose a fresh directory to rebuild it.
The original `client/public/tiles/` compilation is flat. Use the converted
world with a viewer configured for `terrain=p1`.

## Drive and inspect

```bash
python -m examples.valdrada.demo_manhattan "$WORLD" harlem "$WORK/harlem"
python -m examples.valdrada.demo_manhattan "$WORLD" times-square "$WORK/times-square"
```

Give each run a fresh output directory. Default speed is 1.5 m/s with
wall-clock pacing. `--fast` removes pacing. The process fails on a simulation
fault, timeout, zero accepted commands or a final position error above 1 m.

- `report.json` contains distance, elapsed time, swaps, waits, rejected windows,
  touched surfaces and `status.target_error_m`.
- `travel.json` records rover poses, speed, wheel loads and active window centers
  at 25 Hz for replay.
- `windows.json` stores the collision geometry for each active window.

[SimModule](../../dimos/sim2/module.py) steps MuJoCo at 500 Hz. At 250 Hz the
[driver](demo_manhattan.py) receives simulated wheel encoder and body yaw rate
samples projected from Sim2 state. It integrates odometry from a known start
and follows surveyed waypoints by sending wheel velocity targets at 50 Hz over an
in-process LCM bus. The driver also knows where to slow down in Harlem. The
recorder uses simulator poses to evaluate and replay the run. The pilot has
no live localization correction, perception or obstacle avoidance.

## Watch a run

Start the read-only local viewer with the directory of a completed run.

```bash
node examples/valdrada/watch.mjs "$VALDRADA" "$WORK/harlem" golden
# Alternatively, after stopping the server
node examples/valdrada/watch.mjs "$VALDRADA" "$WORK/times-square" dusk
```

Open the loopback URL printed by the server in a WebGL2 browser. Allow the
client to load the city and warm its shaders. Press Play or drag the timeline.
Overhead looks below the tree canopy and cuts off tall objects.
Collision shows the active triangles in mint
and the obstacle hulls in amber, lifted by 18 mm for readability. Tire tread,
rounded edges and labels are cosmetic. The viewer uses the pinned client's
in-memory Vite module and leaves the checkout untouched.

For a **live** session run these commands in the same shell and use the
printed URL as soon as the first snapshot arrives.

```bash
python -m examples.valdrada.demo_manhattan "$WORLD" harlem "$WORK/live" --live &
node examples/valdrada/watch.mjs "$VALDRADA" "$WORK/live" day
```

The example publishes a rolling pair of local files from outside the
physics loop. The observer may skip samples while loading or rendering.
It holds the last frame when the run finishes. Stop the viewer with Ctrl+C
and restart it on the completed directory to replay from the beginning.
This is a spectator camera. It supplies no images to the robot. Visual traffic
is independent of the physics and may cross the rover's path.

## Extending coverage

The [tile reader](valdrada_tiles.py) supplies immutable surface triangles and
convex obstacle proxies to the [streaming backend](../../dimos/sim2/streaming/).
The example uses 18 m × 18 m collision windows with a nominal 5 m stride.
Source tile IDs use east and south indices. Custom routes use a JSON array
of `[east, north, up]` waypoints in metres relative to Valdrada's anchor
(40.7831, −73.9712). Pass the JSON file in place of a route name.

For a new route, convert all tiles touched by the windows plus a one-tile
halo to include geometry extending across borders. Use small batches when
preparing large areas. Missing owner tiles raise an error. Empty areas such
as open water receive no synthetic floor. Check the intended deck manually
on bridges and overpasses because `City.height_at` selects the highest
eligible surface. Building walls follow footprint edges. Furniture uses
simplified boxes. Interiors, moving traffic, pedestrians and many decorative
meshes have no collision in this example.

## Credits

[Valdrada](https://github.com/mkturkcan/valdrada) supplies the city and terrain
processing code. The compiled city and derived tiles are under ODbL 1.0,
© OpenStreetMap contributors. Retain the attribution on rendered media and
credit CARLA Simulator (carla.org), CC BY 4.0, when using its vehicles. Consult
[Valdrada's licensing notes](https://github.com/mkturkcan/valdrada/blob/30009f5/LICENSING.md)
for individual models and textures. Keep the downloaded banks and derived
data outside the DiMOS checkout.
