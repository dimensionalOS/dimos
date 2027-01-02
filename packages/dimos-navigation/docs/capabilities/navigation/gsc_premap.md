# Recording a premap for relocalization

A premap is a map you make once, from a recording. Give it to the GSC loop closure module
([`gsc-pgo`](/packages/dimos-navigation/python/dimos/navigation/gsc_pgo/modules/gsc_pgo.py)) and the robot finds where it is on that map
when it starts somewhere it has been before.

There are three parts: record the area, turn the recording into a premap, and point `gsc-pgo` at it.

## With dimOS Desktop

### 1. Install dimOS Desktop

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos-desktop-releases/main/install.sh | bash
```

Then open http://localhost:5555.

### 2. Record the area

1. Start your robot's blueprint.
2. Open the Controller app and click **Record**.
3. Drive through the whole area. Coming back past where you started helps the map close its loops.
4. Click **Record** again to stop. The recording is saved in Desktop's recordings folder (`~/.dimos/recordings`).

![The Controller app, with the Record button](gsc_premap/controller_record.webp)

### 3. Build the premap in the Map Editor

You need Map Editor [v0.3.15](https://github.com/dimensionalOS/dim-map-editor/releases/tag/v0.3.15) or newer.
Older versions smear or double the walls of a walking robot with two lidars, like the M20.

1. Open the Map Editor and click **Pick a recording**. Pick the recording from step 2.

   ![The Map Editor, with the Pick a recording button](gsc_premap/map_editor_pick.webp)

2. The **Generate the map** window opens (or click the **Generate the map** button at the top left).
   Open **Details**, then tick **include** on **GSC premap (to relocalize on)**.
3. Click **Generate corrected map**.

   ![The Generate the map window, with the GSC premap step ticked](gsc_premap/map_editor_generate.webp)

The premap is written into the recording file itself. Its name is the map's name: `v1` for a recording's first map.

### 4. Point GSC at the premap

1. Pick your blueprint in the Launcher, then click **Details** on the bottom bar. This opens the Dimos Engine view.

   ![Desktop's bottom bar, with the Details button](gsc_premap/desktop_details.webp)

2. Click **Configure**.

   ![The Dimos Engine view, with the Configure button](gsc_premap/engine_configure.webp)

3. Type `premap` in the search box. Under **GscPGO**, set:
   - **premap file**: the recording's full path, for example `/home/me/.dimos/recordings/my_area.mcap`.
   - **premap name**: the map's name from step 3 (`v1`).
4. Click **Done**, then relaunch the blueprint. The config is saved for every launch of this blueprint.

   ![The Config window, with the search box](gsc_premap/engine_config_search.webp)

The pictures show the `mid360-pointlio` blueprint. Your blueprint needs the `gsc-pgo` module in it (see
[Add GSC to a blueprint](#add-gsc-to-a-blueprint)).

If the blueprint is already running, you can pick **GscPGO** in the module list instead and change its config
there. Desktop restarts just that module. Restart **ScanContext** after it too, so it drops the old map and the
old run's keyframes.

### 5. Watch it relocalize

At first GSC builds its own map from where the robot starts. Once enough loops between the live map and the premap
agree, it places the premap and the live map lines up with it. From then on the premap's frame (`map/v1`) is on tf.

![The robot relocalizing on a premap](https://github.com/user-attachments/assets/dddedc7f-0593-47d4-bed3-d7b165794c80)

The grey-blue points are the premap. The colored points and the path are the live run, which started cold and was
placed on the premap 112 s in.

## With the command line

### 1. Record the area

```sh skip
dimos --record run <your-blueprint>
```

The recording lands at `recordings/<run-id>/memory.db`. `--record mcap` writes an `.mcap` instead. GSC reads either.

### 2. Build the premap

The Map Editor does this from the command line too. Desktop must be running.

```sh skip
dimos-desktop run dim-map-builder post-open path: /full/path/to/memory.db
dimos-desktop run dim-map-builder post-sessions-id-generate-premap current
```

This is the same step as ticking **GSC premap** in the Map Editor. It runs in the background and also makes the
corrected tf first if the recording has none. Check on it with:

```sh skip
dimos-desktop run dim-map-builder get-sessions-id current
```

### 3. Run with the premap

```sh skip
dimos run <your-blueprint> \
    --gscpgo.premap-file /full/path/to/memory.db \
    --gscpgo.premap-name v1
```

`dimos run <your-blueprint> --help` lists every `gsc-pgo` setting.

### Add GSC to a blueprint

`gsc-pgo` reads one lidar stream named `cloud` and the tf from `odom` to the robot's body frame. Its loop closure
candidates come from the `scan-context` module ([`scan_context`](/packages/dimos-navigation/python/dimos/navigation/scan_context/modules/scan_context.py)), which
also searches the premap, so add both. For example, on a Mid-360 with Point-LIO:

```python
from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_pointlio
from dimos.navigation.gsc_pgo.modules.gsc_pgo import GscPGO
from dimos.navigation.scan_context.modules.scan_context import ScanContext

mid360_pointlio_gsc = autoconnect(
    mid360_pointlio,
    GscPGO.blueprint(body_frame="mid360_link"),
    ScanContext.blueprint(),
).remappings([(GscPGO, "cloud", "lidar")])
```

Put it in a blueprints file under a package's `python/dimos/`, then run
`pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` so
`dimos run mid360-pointlio-gsc` can find it.

## Premap settings

| Setting                             | Default        | What it does                                                                                         |
|-------------------------------------|----------------|------------------------------------------------------------------------------------------------------|
| `premap_file`                       | `""` (none)    | The recording (`.db` or `.mcap`) holding the premap.                                                 |
| `premap_name`                       | `v1`           | The map's name in that recording.                                                                    |
| `premap_frame`                      | `""`           | The tf frame of the placed premap. Empty means `map/<premap_name>`.                                  |
| `premap_tf_mode`                    | `premap_only`  | `premap_only`: tf `map` to the premap frame. `relocalization_module`: tf `world` to the premap frame. |
| `premap_world_frame`                | `world`        | The fixed frame used by `relocalization_module` mode.                                                |
| `relocalization_accept_probability` | `0.0`          | How sure GSC must be before it places the premap. `0` uses `closure_gnc_inlier_probability` (0.95).  |

If the file has no premap by that name, GSC logs an error that lists the premap names the file does have, then runs
without a premap.
