ptm can="can1" camera_serial="CP0T963000Z7":
  uv run dimos run piper-policy-teleop \
    --piperconnection.can-port {{can}} \
    --wristcamera.hardware.usb-serial {{camera_serial}}

human can="can1" camera_serial="CP0T963000Z7":
  uv run dimos run demo-piper-policy-teleop-human \
    --piperconnection.can-port {{can}} \
    --wristcamera.hardware.usb-serial {{camera_serial}}

policy can="can1" camera_serial="CP0T963000Z7":
  uv run dimos run demo-piper-policy-teleop-policy \
    --piperconnection.can-port {{can}} \
    --wristcamera.hardware.usb-serial {{camera_serial}}
