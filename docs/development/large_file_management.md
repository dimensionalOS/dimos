# Data Loading

The [`get_data`](/packages/dimos-core/python/dimos/utils/data.py) function gives the path to a dataset: test data, a recording or model files. It downloads the dataset the first time it is asked for.

## Basic Usage

```python
from dimos.utils.data import get_data

# Get path to a data file/directory
data_path = get_data("b8cf30439b41033ccb04b09b9fc8388d/cafe.jpg")
print(f"Name: {data_path.name}")
print(f"Exists: {data_path.exists()}")
```

```results
Name: cafe.jpg
Exists: True
```

## References

A dataset is a `.tar.gz` archive in a public bucket. The code names it with a reference:

```text
b8cf30439b41033ccb04b09b9fc8388d/cafe.jpg
bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/lidar
```

- The first part is the first 32 hex digits of the SHA-256 of the archive.
- The rest is a path inside the archive. An archive holds one dataset, a file or a folder, under the name of the dataset.

The reference is in the code, so every commit and every release names exactly the data it was written for. A changed dataset is a new archive with a new reference. The old one stays in the bucket, and older commits keep working.

## How It Works

<details>
<summary>Pikchr</summary>

```pikchr fold output=assets/get_data_flow.svg
color = white
fill = none

A: box "get_data(reference)" rad 5px fit wid 170% ht 170%
arrow right 0.4in
B: box "Check" "store/{hash}" rad 5px fit wid 170% ht 170%

# Branch: exists
arrow from B.e right 0.3in then up 0.4in then right 0.3in
C: box "Return path" rad 5px fit wid 170% ht 170%

# Branch: missing
arrow from B.e right 0.3in then down 0.4in then right 0.3in
D: box "Download" rad 5px fit wid 170% ht 170%
arrow right 0.3in
E: box "Check SHA-256" rad 5px fit wid 170% ht 170%
arrow right 0.3in
F: box "Unpack" rad 5px fit wid 170% ht 170%
arrow right 0.3in
G: box "Return path" rad 5px fit wid 170% ht 170%
```

</details>

![output](assets/get_data_flow.svg)

1. Checks if `{store}/{hash}/` exists. The store is `~/.cache/dimos/data`. All checkouts and installed packages on a machine share it.
2. If missing, downloads `{hash}.tar.gz` from the bucket and checks its SHA-256 against the hash
3. Unpacks the archive to `{store}/{hash}/`
4. Returns the `Path` to the file/directory. A path that the archive does not hold raises `FileNotFoundError`.

Git, Git LFS and a checkout are not needed.

### The Store Is Read-Only

Every checkout reads the same copy of a dataset, so nothing may change it:

- Unpacked files and folders have no write permission.
- SQLite recordings in the store are opened as immutable snapshots.
- [`writable_data_path`](/packages/dimos-core/python/dimos/utils/data.py) refuses a path in the store. [`generated_sibling`](/packages/dimos-core/python/dimos/utils/data.py) and [`get_generated_data_dir`](/packages/dimos-core/python/dimos/utils/data.py) give a place for output that would otherwise be written next to its input.

`dimos cache clean` removes the store. It does not touch a store that `DIMOS_DATA_CACHE` moved. Delete that one by hand, after `chmod -R u+w` gives the write permission back.

## Common Patterns

### Loading Images

```python
from dimos.utils.data import get_data
from dimos.msgs.sensor_msgs.Image import Image

image = Image.from_file(get_data("b8cf30439b41033ccb04b09b9fc8388d/cafe.jpg"))
print(f"Image shape: {image.data.shape}")
```

```results
Image shape: (771, 1024, 3)
```

### Loading Model Checkpoints

```python skip
from dimos.utils.data import get_data

model_dir = get_data("cd452096f91415ce7ca90548a06a8735/models_edgetam")
checkpoint = model_dir / "edgetam.pt"
print(f"Checkpoint: {checkpoint.name} ({checkpoint.stat().st_size // 1024}KB)")
```

```results
Checkpoint: edgetam.pt (54801KB)
```

### Loading Recorded Data for Replay

```python skip
from dimos.utils.data import get_data
from dimos.utils.testing.legacy_pickle import LegacyPickleStore

data_dir = get_data("bee487130eb662bca73c7d84f14eaea0/unitree_office_walk")
replay = LegacyPickleStore(data_dir / "lidar")
print(f"Replay {type(replay).__name__} loaded from: {data_dir.name}")
print(replay.find_closest_seek(1))
```

```results
Replay LegacyPickleStore loaded from: unitree_office_walk
{'type': 'msg', 'topic': 'rt/utlidar/voxel_map_compressed', 'data': {'stamp': 1751591000.0, 'frame_id': 'odom', 'resolution': 0.05, 'src_size': 77824, 'origin': [-3.625, -3.275, -0.575], 'width': [128, 128, 38], 'data': {'points': array([[ 2.725, -1.025, -0.575],
       [ 2.525, -0.275, -0.575],
       [ 2.575, -0.275, -0.575],
       ...,
       [ 2.675, -0.525,  0.775],
       [ 2.375,  1.175,  0.775],
       [ 2.325,  1.225,  0.775]], shape=(22730, 3))}}}
```

### Loading Point Clouds

```python skip
from dimos.utils.data import get_data
from dimos.mapping.pointclouds.util import read_pointcloud

pointcloud = read_pointcloud(get_data("8d2c44f39573a80a65aeb6ccd3fcb1c8/apartment") / "sum.ply")
print(f"Loaded pointcloud with {len(pointcloud.points)} points")
```

```results
Loaded pointcloud with 63672 points
```

## Adding New Data

[`bin/data-push`](/bin/data-push) publishes a file or a folder and prints its reference:

```sh skip
aws sso login --profile dev        # once a day
bin/data-push data/my_dataset
```

It needs the AWS CLI and the `dev` profile. Paste the reference into the code.

The file or folder gives the dataset its name, which may only have letters, digits, `_`, `.` and `-`. A symbolic link in it has to be relative and has to point into the dataset.

The bucket is public. An upload cannot be replaced, and only an admin can delete it. Do not push private data.

To change a dataset, run the same command on the changed copy. It prints a new reference and lists the tracked files that name an older version. `--rewrite` replaces them.

## Local and Generated Data

A name that is not a reference is a path in `data/` of the checkout. That folder is not tracked by git. It is the place for a dataset you are still building and for output that dimOS generates. An upgraded installation continues using its managed checkout's `repo/data/` folder if it exists. A fresh installation uses its state folder, `$XDG_STATE_HOME/dimos` (normally `~/.local/state/dimos`).

```sh skip
cp -r my_dataset/ data/      # get_data("my_dataset") finds it
```

## Settings

| Variable | Effect |
|----------|--------|
| `DIMOS_DATA_CACHE` | Another folder for the store, for example a volume that persists in CI or Docker |
| `DIMOS_DATA_DIR` | A complete data folder. Nothing is downloaded, see below. |
| `DIMOS_DATA_URL` | Another base URL for the archives, for example a mirror of the bucket |
| `DIMOS_DATA_MAX_DOWNLOAD_BYTES` | A download larger than this fails. CI sets it for the tests that do not run on the self-hosted runner. |

### A Data Directory Without a Repository

Set `DIMOS_DATA_DIR` to the unpacked assets shipped with an installation. dimOS can look up those assets offline. Individual blueprints can have additional dependencies. For example, Alfred obtains its OpenArm description from a separate Git asset cache. An installation can ship those descriptions too, see [`DIMOS_ROBOT_ASSETS_DIR`](/packages/dimos-core/python/dimos/robot/assets/README.md#descriptions-shipped-with-an-installation).

```sh skip
DIMOS_DATA_DIR=/opt/dimos/data dimos --simulation run unitree-go2
```

`get_data(name)` returns `$DIMOS_DATA_DIR/{name}`, for a reference and for any other name. So the directory holds `{hash}/cafe.jpg` for a reference, as the store does, and `cafe.jpg` for a name. A name that is not there raises `FileNotFoundError` with the name and the directory. Nothing is downloaded, cloned or extracted.

The directory can be mounted read-only. Close SQLite recordings before packaging them so committed transactions are checkpointed into the database. Replay opens packaged recordings as immutable snapshots without creating journal files.

With this setting, generated scene packages, benchmark exports, and named legacy pickle recordings go under `$XDG_STATE_HOME/dimos` (normally `~/.local/state/dimos`). A named legacy recording or benchmark export in the state directory takes precedence when reopened by its consumer. Keep explicit output paths outside the packaged directory.

## Sample Recordings

A command line takes a reference where it takes a recording, for example `dimos --replay --replay-db e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice run unitree-go2`. A `.db` reference can be given without the suffix.

| Recording | Reference |
|-----------|-----------|
| Go2, 60 s, the default of `--replay` | `8a19846a0adf5755815fd039492c0255/go2_short` |
| Go2, big office | `e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice` |
| Go2, Hong Kong office | `d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office` |
| Go2 DDS, stairs | `9a611351920b768fccb6846a22604778/go2_dds_stairs` |
| Go2 DDS, China office indoors | `e31752937f0edbe32bafdbb47950eb82/go2_china_office_indoor` |
| Go2 DDS, stairs, raw (MCAP, opens through `Go2McapStore`) | `8ad28ba489eb66eb42b6a636e6060d44/go2_dds_stairs.mcap` |
| G1, SF office | `a9c3da0a657297ccbf96ed350ecd9c02/g1_sf_office.db` |
| Mid-360, shake and stairs (pcap) | `d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap` |
| Mid-360 on a Go2, SF office outdoors | `a18199b11bd440f74569823eb6a5c553/go2_mid360_sf_office_outdoors_2026-05-29` |
| The map of that recording | `83d7343f2f87bf6a13bc9be10aad4a8a/go2_mid360_sf_office_outdoors_2026-05-29_map.db` |

## Datasets That Were in Git LFS

Datasets used to be `.tar.gz` archives in `data/.lfs/`, tracked by Git LFS and named without a hash, as in `get_data("cafe.jpg")`. That folder is gone, and a name is only looked up as local data. A pre-commit hook refuses a tracked file in `data/`.

A branch that still adds `data/.lfs/my_dataset.tar.gz` publishes the dataset and removes the archive:

```sh skip
bin/data-push data/my_dataset      # prints the reference to use in the code
git rm data/.lfs/my_dataset.tar.gz
```

The archives that were in `data/.lfs/` are in the bucket as they were. Their reference is the first 32 hex digits of the `oid sha256:` line of the pointer, then the name: `git show <commit>:data/.lfs/cafe.jpg.tar.gz` prints the pointer.
