# RealSense

Capture is the rust module in `rust/`, built with nix (librealsense2 is not in the root shell):

```bash
cd dimos/hardware/sensors/camera/realsense/rust && nix build -L -f ../../../../../../native/rust dimos-realsense
```

`camera.py` launches `result/bin/realsense_native` and runs that build by itself when the binary is missing. `dimos run real-sense-camera-vis --enable-pointcloud true` shows color, depth and the cloud in Rerun.
