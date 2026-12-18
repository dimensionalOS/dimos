# Piper Integration

## Optional SLCAN setup

Use this separate path only with a serial-CAN adapter, such as `/dev/ttyACM0`;

```bash
sudo slcand -o -c -s8 /dev/ttyACM0 can0
sudo ip link set can0 up
```

This is a separate prerequisite for serial-CAN adapters. It is not needed when
the Piper adapter already exposes a native SocketCAN interface.

## Bring up a native Piper CAN interface

Piper uses SocketCAN at 1,000,000 bit/s. For the default vendor setup, use
the dimOS CLI to configure an existing CAN interface and bring it up:

```bash
dimos hardware can setup can0
```

For a non-default bitrate, pass `--bitrate` explicitly:

```bash
dimos hardware can setup can0 --bitrate 500000
```

The command prints each privileged operation before requesting sudo. Verify the
interface before starting a blueprint:

```bash
dimos hardware can status can0
```

## Run a Piper blueprint

Give `PiperConnection` the CAN interface of the arm:

```bash
dimos run coordinator-piper --piperconnection.can-port can0
```

For keyboard Cartesian teleoperation, use:

```bash
dimos run keyboard-teleop-piper --piperconnection.can-port can0
```

The WebXR teleoperation composition is available as:

```bash
dimos run teleop-webxr-piper --piperconnection.can-port can0
```

`coordinator-piper`, `keyboard-teleop-piper` and `teleop-webxr-piper` also run a
simulated Piper in MuJoCo with `dimos --simulation run ...`, with no CAN port, or on a mock Piper
with `--choice arm=mock` instead of the CAN port. `coordinator-cartesian-ik-mock`
runs Cartesian IK on a mock Piper.

These blueprints drive the arm with its own position controller and its gripper.
`PiperConnection` with `mit: true` drives it joint by joint in MIT mode instead,
gravity compensated, with its calibration file applied, but without the gripper:
these blueprints turn the gripper on, so they cannot switch to MIT mode.
`piper-calibrate` uses that mode. See
[Calibrate an MIT-mode arm](/docs/capabilities/manipulation/arm_calibration.md#the-agilex-piper).
