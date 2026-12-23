# Phone Teleop

Teleoperation via smartphone motion sensors. Tilt to drive.

## Architecture

```
Phone Browser  ──WebSocket──→  Embedded HTTPS Server  ──→  PhoneTeleopModule
(sensors + button)              (port 8444)                  (delta → velocity)
```

## Running

```bash
dimos run teleop-phone-go2     # Go2
dimos run teleop-phone         # Generic ground robot
```

Open `https://<host-ip>:8444/teleop` on phone. Accept cert, allow sensors, connect, hold to drive.

The first phone holding the button controls the robot. Other tabs can connect and disconnect without taking control.
Releasing the button or disconnecting that phone stops the robot immediately. The browser sends a sample only after
both orientation and motion have updated. If no new sample arrives for `input_timeout_s` (0.5 s), the module
disengages and publishes a zero twist.

## Subclassing

| Method | Purpose |
|--------|---------|
| `_handle_engage()` | Customize engage/disengage logic |
| `_publish_msg()` | Change output format |

`self._lock` is already held — don't acquire it in overrides.

## File Structure

```
phone/
├── phone_teleop_module.py   # Base module
├── phone_extensions.py      # SimplePhoneTeleop
├── blueprints.py
└── web/static/index.html    # Mobile web app
```
