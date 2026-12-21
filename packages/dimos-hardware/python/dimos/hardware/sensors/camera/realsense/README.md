# RealSense

Capture is the rust module in `packages/dimos-hardware/crates/dimos-realsense`, built with nix (librealsense2 is not in the root shell):

```bash
cd packages/dimos-hardware/crates/dimos-realsense && nix build -L -f ../../../dimos-core/crates dimos-realsense
```

`camera.py` launches `result/bin/realsense_native` and runs that build by itself when the binary is missing. `dimos run real-sense-camera-vis --enable-pointcloud true` shows color, depth and the cloud in Rerun.
