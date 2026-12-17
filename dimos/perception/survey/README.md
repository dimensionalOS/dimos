# Measure a workspace from recorded observations

These offline tools use existing DimOS recordings, calibrated views and metric returns. They do not need a robot connection, a simulator or a GPU. All lengths are in metres.

## Inspect a recorded walk

```sh
python -m dimos.perception.survey.capture walk.db --odometry-stream odometry
```

The report covers the common acquisition interval, gaps, motion and map coverage. The recording needs `lidar_raw`, `imu_raw`, odometry and `global_map` streams. Use `--prefix` when they share a namespace. A map and camera registered on separate visits can disagree where objects moved.

## Check depth in a calibrated view

Use `read_lidar` with a saved N×3 XYZ array, PLY, PCD or recording. Here the camera and returns are already in the same frame. The camera looks along positive Z with X right and Y down. The projection uses rectified pixels and keeps the nearest optical depth in each pixel. Zero means no return.

```python
import numpy as np

from dimos.perception.survey.landmarks import CameraView
from dimos.perception.survey.lidar import project_returns

view = CameraView(
    center=(0, 0, 0),
    camera_from_world=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    intrinsics=(400, 320.5, 240.5, 0),
    width=640,
    height=480,
)
depth = project_returns(view, np.array([[0, 0, 2], [0, 0, 3]], dtype=np.float32))
assert depth[240, 320] == 2
assert np.count_nonzero(depth) == 1
```

For raw scans, pass a `Rig` to `read_lidar`. Supply the transform from the scanner into the odometry child frame. The quaternion order is XYZW. The time offset is added to the measured return time before pose interpolation. Inspect the returned frame names, timing sources and count of points outside pose coverage. See [the recorded sweep test](test_lidar.py) for a complete in-memory example with a temporary recording.

## Measure distances and observed finishes

- [Landmarks](landmarks.py) triangulates reviewed pixels. `measure(folder)` reads `cameras.json` and `review.json`. Bind the review to the SHA-256 of the camera file. Keep the lengths used to set scale separate from independent checks. [The synthetic camera tests](test_landmarks.py) show the input models.
- [Appearance](appearance.py) rectifies calibrated image samples on a measured rectangular surface. Supply optical depth for occlusion tests. Keep the mask returned by `texture` with the image so a reviewer can distinguish measured texels from interpolated regions. [The surface tests](test_appearance.py) cover occlusion, lighting and repetition.
