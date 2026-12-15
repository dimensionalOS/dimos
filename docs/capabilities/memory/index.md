# Spatial Memory

Search recorded camera frames by text with CLIP and plot the matches on a map. Each marks a past camera pose, not the object’s current location.

## Open the recording

Use the `perception` extra included in `base`. The first run downloads the Go2 recording and CLIP weights if needed. With [dimOS 0.0.16.post1](https://github.com/dimensionalOS/dimos/blob/v0.0.16.post1/docs/capabilities/memory/index.md), omit the hash prefixes in both `get_data` calls.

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

Open `go2_bigoffice.db` with [SqliteStore](/dimos/memory/store/sqlite.py) and check which streams it contains.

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

The recording already contains image embeddings. [Stream.search](/dimos/memory/stream.py) ranks frames by cosine similarity to the text embedding. Each result includes the timestamp and, when available, the pose of the camera.

```python title="Python" session=mem output=none
from dimos.models.embedding.clip import CLIPModel

clip = CLIPModel()
search_vector = clip.embed_text("shop")
for match in store.streams.color_image_embedded.search(search_vector, k=5):
    print(match.ts, match.pose, match.similarity)
```

Inspect `match.data` inside the loop to check each image. For the most recent sighting among verified matches, compare their timestamps. You can also [plot similarity over time](/docs/capabilities/memory/plot.md#semantic-search). If the recording lacks [poses](/docs/usage/recording.md#spatial-queries), `match.pose` is `None`.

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

The sample already contains embeddings. If you want to make your own, save them to a separate in-memory stream. On `main`, downloaded datasets are read-only.

```python title="Python" session=mem skip
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.sensor_msgs.Image import Image
from dimos.memory.transform import QualityWindow
from dimos.memory.embed import EmbedImages

scratch = MemoryStore()
embedded = scratch.stream("color_image_embedded", Image)

# Downsample to 2Hz, filter dark images, then embed
pipeline = (
    store.streams.color_image.filter(lambda obs: obs.data.brightness > 0.1)
    .transform(QualityWindow(lambda img: img.sharpness, window=0.5))
    .transform(EmbedImages(clip))
    .save(embedded)
)

print(pipeline)

```

Iterate the pipeline to populate `embedded`, or call `pipeline.drain()`. You can then query `embedded.search(search_vector, k=5)`.

```python session=mem skip
for count, obs in enumerate(pipeline, start=1):
    print(f"  [{count}] ts={obs.ts:.2f} pose={obs.pose}")
```

## Map the search results

Use the sample's existing embeddings to draw the matching observations on the full map.

```python title="Python" session=mem output=none
drawing = Space()
drawing.add(global_map)

drawing.add(store.streams.color_image_embedded.search(search_vector))

drawing.to_svg("assets/embedding.svg")
```

![output](assets/embedding.svg)

To focus on the top 30 matches, draw only the LiDAR scans near their timestamps.

```python title="Python" session=mem output=none
from dimos.models.embedding.clip import CLIPModel
from dimos.mapping.voxels.module import VoxelMapTransformer
drawing = Space()

# this is defined here, but not executed
matches = store.streams.color_image_embedded.search(search_vector, k=30)

print(matches) # Stream("color_image_embedded") | vector_search(k=50)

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

let's view those images

```python title="Python" session=mem
plot_mosaic(matches.map(lambda obs: obs.data).to_list(), "assets/grid.png")
```

![output](assets/grid.png)

## Live camera data

For a running robot, choose the kind of history you need:

- [`SemanticSearch`](/dimos/memory/semantic_search.py) embeds selected camera frames as they arrive. Its `search` skill returns a matching camera pose.
- The experimental [`SpatialMemory`](/dimos/perception/experimental/spatial_perception.py) in `unitree-go2-spatial` indexes images and poses in ChromaDB. By default, `new_memory=True` clears the configured database directory on startup. Use a dedicated directory.
- The experimental [`TemporalMemory`](/dimos/perception/experimental/temporal_memory/README.md) uses a vision-language model to track entities and relationships across windows of video.

To ask about the current view instead, see [Visual questions on a Unitree Go2](/docs/capabilities/agents/vision.md).
