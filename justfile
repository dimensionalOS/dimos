ptm:
  uv run dimos run piper-policy-teleop \
    --piperconnection.can-port can1 \
    --wristcamera.hardware.usb-serial CP0T963000Z7

human:
  uv run dimos run demo_piper_policy_teleop_human \
    --piperconnection.can-port can1 \
    --wristcamera.hardware.usb-serial CP0T963000Z7

policy:
  uv run dimos run demo_piper_policy_teleop_policy \
    --piperconnection.can-port can1 \
    --wristcamera.hardware.usb-serial CP0T963000Z7
