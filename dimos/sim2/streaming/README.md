# Streaming MuJoCo collision in Sim2

Use `StreamingMujocoBackend` with an ordinary Sim2 scene when the static
surroundings are too large to compile all at once. The scene supplies the
robot, actuators, sensors and movable bodies. Omit any infinite floor that
would mask the streamed surfaces. The base scene must contain a free joint.

A backend factory creates the tile reader inside the simulation process.
For example, given an application-specific `open_index()` and `robot_scene`

```python
from dimos.sim2.module import SimModule
from dimos.sim2.streaming.backend import StreamConfig, StreamingMujocoBackend


def make_backend() -> StreamingMujocoBackend:
    return StreamingMujocoBackend(
        open_index(),
        StreamConfig(origin=(4000.0, 2500.0, 17.0), half_extent=12.0, stride=6.0),
    )


world = SimModule.blueprint(scene=robot_scene, backend=make_backend, dt_ns=2_000_000)
```

[The Manhattan example](../../../examples/valdrada/README.md) includes a
working reader and a single-process driver. For offline stepping, pass
`scene=robot_scene` directly to a fresh backend, use `advance` as with
`MujocoBackend`, and call `close()` on exit.

## Source contract

Implement `dimos.sim2.streaming.geometry.CollisionSource.query(xmin, ymin, xmax, ymax)`.
One worker calls the reader. Each result is a stable string ID and a finite
float64 array of XYZ points in metres, Z up. Bounds are inclusive in source
coordinates. The Sim2 origin is the configured point in those coordinates.
Orientation is unchanged. Reserve the `stream/` geometry name prefix.

- Supply every whole piece intersecting the query. A conservative superset
  works. Keep IDs, vertex order and coordinates identical in overlapping
  queries and on revisits. Bound the reader's own cache.
- Three points describe a surface. The compiler adds thickness downwards
  or behind the winding of a steep face. Four or more noncoplanar points
  describe a convex solid. Split concave objects before returning them.
  All pieces use collision bits 1 and group 3.
- Raise on unavailable coverage. An empty result represents genuine empty
  space. A failed build propagates to the simulation and never creates a floor.

## Operation and limits

The focus defaults to the first free root. Supply `focus` by root ID and
optional `route` hints in **local** XY. Velocity, observed build times and
braking distance determine prefetch. The backend never commands the robot.
Set `guard` larger than the maximum horizontal reach from each root plus
one step's travel. At the guard the backend waits for safe coverage or
faults. This can miss a wall-clock deadline.

A single worker builds the next model while the current model integrates.
At a step boundary the backend checks topology, actuator layout, contacting
surfaces and contact pairs. It transfers MuJoCo integration state including
solver history, preserves active servo gains, and refreshes mounted geometry
indices. Do not retain native model, data or geometry handles across steps.
Use stable names. Direct custom edits to the compiled model are unsupported.

All dynamic bodies remain resident. Separated free roots get extra support
regions up to `max_regions`. Account for fixed-base mechanisms separately.
This does not page arbitrary dynamic city objects. `max_pieces` bounds
geometry count per compiled model. The live model, one in-flight build and
`cache_size` previous models can coexist. Monitor `swaps`, `waits`, `hits`,
`rejected`, `min_margin` and the last 256 `history` records (including setup).

Only MuJoCo collision is streamed. Scene USD and independent sensor backends
do not automatically acquire this geometry. Give those consumers their own
view of the same source and origin.
