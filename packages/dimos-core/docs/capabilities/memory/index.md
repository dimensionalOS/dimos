# Spatial Memory

Use `dimos.memory` to search recorded camera frames by text and plot the matches on a map. Each point marks where the camera was, not where the object is now.

This example searches an existing recording. In the [Go2 blueprints](/packages/dimos-unitree/docs/platforms/quadruped/go2/index.md#available-blueprints), `unitree-go2-memory` adds a recorder that is disabled during replay.

## Open the recording

The example needs `dimos-models` and `dimos-mapping`, which a checkout has. In dimOS 0.0.16.post1 it is the `perception` extra, included in `base`. The first run downloads the Go2 recording and CLIP weights if needed. With [dimOS 0.0.16.post1](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/docs/capabilities/memory/index.md), omit the hash prefixes in both `get_data` calls.

<details>
<summary>Python</summary>

```python title="Python" fold session=mem output=none
import pickle
from dimos.mapping.pointclouds.occupancy import general_occupancy, simple_occupancy, height_cost_occupancy
from dimos.mapping.occupancy.inflation import simple_inflate
from dimos.memory.vis.color import Color
from dimos.memory.transform import downsample, throttle, speed, smooth
from dimos.memory.vis.space.space import Space
from dimos.memory.vis.space.elements import Point
```

</details>

Open `go2_bigoffice.db` with [SqliteStore](/packages/dimos-core/python/dimos/memory/store/sqlite.py) and check which streams it contains.

```python title="Python" session=mem
from dimos.memory.store.sqlite import SqliteStore
from dimos.utils.data import get_data

store = SqliteStore(path=get_data("e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice.db"))

for name, stream in store.streams.items():
   print(stream.summary())
```

```results
Stream("color_image"): 4164 items, 2025-12-26 11:09:08 to 2025-12-26 11:14:00 (292.5s, 14.23 Hz, 133.76 MiB)
Stream("color_image_embedded"): 267 items, 2025-12-26 11:09:12 to 2025-12-26 11:14:00 (288.4s, 0.92 Hz, 12.14 MiB)
Stream("lidar"): 2251 items, 2025-12-26 11:09:08 to 2025-12-26 11:14:00 (292.3s, 7.70 Hz, 320.76 MiB)
Stream("odom"): 5465 items, 2025-12-26 11:09:08 to 2025-12-26 11:14:00 (292.5s, 18.68 Hz, 458.97 KiB)
```

## Search recorded images by text

The sample includes CLIP image embeddings. [Stream.search](/packages/dimos-core/python/dimos/memory/stream.py) ranks frames by similarity to the query, not by time.

```python title="Python" session=mem output=none
from dimos.models.embedding.clip import CLIPModel

clip = CLIPModel()
search_vector = clip.embed_text("shop")
for match in store.streams.color_image_embedded.search(search_vector, k=5):
    print(match.ts, match.pose, match.similarity)
```

Check `match.data` to verify each image and `match.ts` for the time. Without [recorded poses](/packages/dimos-core/docs/usage/recording.md#spatial-queries), `match.pose` is `None`.

## Plot the camera stream

```python title="Python" session=mem output=none
global_map = pickle.loads(get_data("68adb344ae040c3f94d61dd058beb39c/unitree_go2_bigoffice_map.pickle").read_bytes())

drawing = Space()

# this is not necessary but we use a global map as a nice base for a drawing
drawing.add(global_map)
drawing.add(store.streams.color_image)
drawing.to_svg("assets/color_image.svg")
```

our drawing system applies turbo color scheme to timestamps by default

![output](assets/color_image.svg)

we can create new streams by querying existing streams, and we can save, further transform or draw those

```python title="Python" session=mem output=none

drawing = Space()
drawing.add(global_map)

drawing.add(
  store.streams.color_image \
  # calculate speed in m/s by checking distance between poses and timestamps of observations
  .transform(speed()) \
  # rolling window average
  .transform(smooth(50)))

drawing.to_svg("assets/speed.svg")
```

![output](assets/speed.svg)

we can do all kinds of things with this, for example map out room lighting

```python title="Python" session=mem output=none
drawing = Space()
drawing.add(global_map)

drawing.add(
  store.streams.color_image \
  # here we will take 4fps because brightness calculation loads the actual image
  # observation.data triggers another db query to fetch the data
  # otherwise observations only hold positions and timestamps
  .transform(throttle(0.25)) \
  # we calculate brightness
  .map(lambda obs: obs.derive(data=obs.data.brightness)))

drawing.to_svg("assets/brightness.svg")
```

![output](assets/brightness.svg)

## Create image embeddings

The sample is read-only. To embed a few frames yourself, save the results in a separate `MemoryStore`:

```python title="Python" session=mem output=none
from dimos.memory.embed import EmbedImages
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.sensor_msgs.Image import Image

scratch = MemoryStore()
embedded = scratch.stream("color_image_embedded", Image)
store.streams.color_image.limit(4).transform(EmbedImages(clip)).save(embedded).drain()
```

## Map the search results

Plot the matches from the original recording on the full map.

```python title="Python" session=mem output=none
drawing = Space()
drawing.add(global_map)

drawing.add(store.streams.color_image_embedded.search(search_vector))

drawing.to_svg("assets/embedding.svg")
```

![output](assets/embedding.svg)

To focus on the top 30 matches, draw only the LiDAR scans near their timestamps.

```python title="Python" session=mem output=none
from dimos.mapping.voxels.module import VoxelMapTransformer
drawing = Space()

# this is defined here, but not executed
matches = store.streams.color_image_embedded.search(search_vector, k=30)

print(matches)

# here we execute it once, and feed it into a global mapper, then draw the map
drawing.add(
   matches.map(lambda obs: store.streams.lidar.at(obs.ts).last()) \
   .transform(VoxelMapTransformer()) \
   .last().data)

# then we add matches to the map
drawing.add(matches)

drawing.to_svg("assets/embedding_focused.svg")
```

```results
Stream("color_image_embedded") | vector_search(k=30)
12:35:32.400 [inf][dimos/mapping/voxels/grid.py  ] VoxelGrid using device: CUDA:0
```

![output](assets/embedding_focused.svg)

<details>
<summary>Python</summary>

```python title="Python" fold session=mem
import matplotlib
import matplotlib.pyplot as plt
import math

def plot_mosaic(frames, path, cols=5):
    matplotlib.use("Agg")
    rows = math.ceil(len(frames) / cols)
    aspect = frames[0].width / frames[0].height
    fig_w, fig_h = 12, 12 * rows / (cols * aspect)

    fig, axes = plt.subplots(rows, cols, figsize=(fig_w, fig_h))
    fig.patch.set_facecolor("black")
    for i, ax in enumerate(axes.flat):
        if i < len(frames):
            ax.imshow(frames[i].data)
            for spine in ax.spines.values():
                spine.set_color("black")
                spine.set_linewidth(0)
            ax.set_xticks([])
            ax.set_yticks([])
        else:
            ax.axis("off")
    plt.subplots_adjust(wspace=0.02, hspace=0.02, left=0, right=1, top=1, bottom=0)
    plt.savefig(path, facecolor="black", dpi=100, bbox_inches="tight", pad_inches=0)
    plt.close()

```

</details>

View the matching frames:

```python title="Python" session=mem
plot_mosaic(matches.map(lambda obs: obs.data).to_list(), "assets/grid.png")
```

![output](assets/grid.png)

For live cameras, [`SemanticSearch`](/packages/dimos-models/python/dimos/memory/semantic_search.py) indexes incoming frames. To ask about the current view instead, see [Visual questions on a Unitree Go2](/packages/dimos-agents/docs/capabilities/agents/vision.md).

To find a moment in camera recordings, describe it in the search field of the
[Recordings app](https://github.com/dimensionalOS/dim-recordings). The app runs
`dimos mem ask --index FILE.sqlite --stdio`, which needs `dimos-models`, and sends it one JSON
request per line. Each gets one line back:

| Request | Answer |
|---|---|
| `{"plan": [KEY]}` | How many pictures of each recording are indexed, and whether it's complete |
| `{"key": KEY, "offset": 0, "frames": [[TIME, PICTURE]], "complete": true}` | `{}` once they are indexed. `PICTURE` is a base64-encoded image file |
| `{"keys": [KEY], "question": "a guitar", "offset": 0}` | `hits`: up to 24 moments with `key` and `ts`, closest first, and in `others` how many more recordings have nearly the same view. `more`: whether there are any after these 24 |

`KEY` is any name for one camera of one recording. You get the closest pictures even if the robot
never saw a guitar. A request that fails gets an `error`, and the worker goes on.
