# Luxonis OAK

`OakCamera` (`camera.py`) streams an OAK-D camera through DepthAI v3: `color_image`, `depth_image` aligned to colour, `camera_info`, `depth_camera_info`, `tf` (`camera_link` down to `camera_color_optical_frame`) and, with `enable_pointcloud`, `pointcloud`.

The SDK is the `oak` extra of `dimos-hardware`, which a checkout installs with `uv sync`. On Linux let your user open the camera (the rule from the Luxonis install docs; replug the camera afterwards):

```bash skip
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Without a checkout, `pip install 'dimos-hardware[oak]'` installs the camera alone, for a robot without a screen. For the viewer, install `dimos-visualization` as well: `pip install 'dimos-hardware[oak]' dimos-visualization`.

`dimos run oak-camera-vis` shows colour, depth and the camera in Rerun; add `--enable-pointcloud true` for the RGBD cloud. Without the viewer it runs the camera alone.

Supported: RVC2 cameras (the OAK-D family). The defaults (1280x720 colour at 15 Hz, depth at 5 Hz, colour MJPEG-encoded on the camera) fit a USB 2 link.

A camera that is still re-enumerating after a relaunch, fails to open, or hangs while it starts is given up after `open_timeout` and brought up again; so is one that is lost or sends no picture for `stall_timeout`. A camera or machine that cannot run the pipeline (no stereo pair with depth on, a size larger than the colour sensor, not an RVC2 OAK, no permission to open any OAK on the bus, or DepthAI refusing the selected one, an unknown `device_id`) is reported once in the log and not retried.
