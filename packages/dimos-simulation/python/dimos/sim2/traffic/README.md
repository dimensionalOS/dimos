# Traffic: where a scene's cars drive and park and its people walk

A scene carries its traffic as data, with no code in it: a `traffic` scope (usually its own layer,
`traffic/traffic.usda`, referenced by the scene) of `Scope` and `Xform` prims. It contains no Gprims, so physics,
lidars and cameras never see it. Each prim applies one codeless API schema, named in its
`apiSchemas` (no plugin needed). Every attribute is named `dimos:traffic:<name>`, and the scope says `dimos:traffic:version = 1`.
Positions are in the prim's frame, and `TrafficMap.from_usd` returns them in the stage's world frame.

| Schema | Prim | Attributes |
|---|---|---|
| `DimosTrafficFlowAPI` | the `traffic` scope | `version`, `people_per_100m`, `cars_per_km`, `jog_share`, `group_share`, `group_size` (min, max), `walk_speed` and `jog_speed` (m/s, min, max), `stop_every` and `stop_for` (s, min, max), `attractor_share`, `park_share` (of cars per minute), `park_for` (s, min, max) |
| `DimosTrafficLaneAPI` | `lanes/<name>` Scope | `centerline` (point3f[], in the travel direction), `width` (float[] per point), `speed` (m/s), `wander` (± m off the centre), `agents` = vehicle, `source` = measured / inferred / guessed, rel `next`, rel `opposite` |
| `DimosWalkwayAPI` | `walkways/<name>` Scope | `centerline`, `width`, `wander`, `closed` (a loop), `agents` = pedestrian, `source`, rel `next`. People walk it either way |
| `DimosWalkAreaAPI` | `areas/<name>` Scope | `outline` (point3f[]), `area` = sidewalk / road / grass / crosswalk, `cost:<agent kind>` (inf means never) |
| `DimosCrosswalkAPI` | `crosswalks/<name>` Scope | `outline`, `source`, rel `lanes` (the lanes it crosses; cars yield to anyone on it) |
| `DimosTrafficJunctionAPI` | `junctions/<name>` Scope | `outline` (the intersection's box, out to its stop lines), rel `lanes` (the connectors crossing it), `phases` (int, how many signal phases; 0 means an all-way stop), rel `phase<k>` (the connectors green together in phase k), `green` and `clearance` (s per phase, green then all red) |
| `DimosTrafficLookAPI` | `looks/<name>` **class** prim | `agents` = vehicle / pedestrian; its child `model` references a model (a path relative to the layer, as the scene's objects name the library) at a scale. An engine's agent body inherits one (`inherits = </…/traffic/looks/<name>>`), so the scene carries the model's files and the engine serves none |
| `DimosParkingSpotAPI` | `parking/<name>` Xform | its transform is the spot's centre and heading. `size` (length, width), `style` = parallel / perpendicular / angled, rel `lane` (the lane it is entered from), `occupant` (the parked car's prim path, a string, since a rel out of a referenced layer is dropped; none means free) |
| `DimosAttractorAPI` | `attractors/<name>` Xform | its transform is where people stand, facing +x. `action` = sit / stand / enter, `dwell` (s, min, max), `radius` (m from a walkway) |
| `DimosTrafficObstaclesAPI` | `obstacles` Scope | `points` (point3f[]) and `radius` (float[]): the circles everyone steers round |

- `map.py` reads and writes this format (`TrafficMap.write_usd`, `TrafficMap.from_usd`).
- `agents.py` is the engine-agnostic runtime (`Traffic(map, seed).step(dt, robots)`). It works in soft rails: each
  agent follows its path at an offset that drifts inside the path's wander band. People walk, jog, stop, dwell at
  attractors and walk in groups, and avoid others with sampled velocities. Cars keep their gap with IDM, wait at
  crosswalks, and park along an S-curve. At a junction a car waits at its lane's end (the stop line) until it may
  take its connector: the connector's phase is green (or, at an all-way stop, it has stopped and its turn has come),
  no car holds a connector crossing its way, and the lane after it has room, so a junction never locks up.
- `tuning.py` (`TrafficTuning`) holds how the runtime behaves where the map's flow says nothing (body sizes,
  avoiding, following, junctions, parking); `constants.py` the format's defaults and the stand-in bodies.
- `agents_usd.py` builds the agents' bodies: per agent a body on x, y, z and yaw position servos off one anchor, its
  colliders touching nothing but in the collision group a lidar casts, its look inherited from the map's looks.
- In a sim2 world, `sim2/modules/traffic.py` (`TrafficSim`, hardware on the scene's `traffic` spawn point) steps the
  runtime on the newest observation (the robots in it as bodies to keep clear of) and servos the bodies to its agents.

A recording's traffic layer is made by the recording2sim_traffic skill (`traffic_layer.py`).

TrafficSim runs in a dedicated Python worker so sensor decoding and relocalization
do not contend with crowd planning for the GIL. It ticks once a period of sim time (rate_hz)
on the latest world observation. If the worker misses
updates, it resumes from the observed body poses and plans one control step, rather
than replaying missed steps. Behaviour timers still advance with world time.
Commands that become older than one control period during computation are dropped;
the next tick starts from the newest observation. This keeps a busy worker from
building a backlog of stale velocities.

Crosswalk occupancy is evaluated in batches, scalar path queries use the uniform
path sampling directly, and candidate velocity scoring uses a cached Numba kernel.
The kernel is warmed during traffic setup so compilation does not delay a control tick.

After a delayed observation, pedestrians retain their current leg when matching their
pose to the walkway. A sidestep near a crossing or parallel return leg must not
reset route progress and send them back along an earlier section.
