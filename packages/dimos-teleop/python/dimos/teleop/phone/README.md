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
The module sends a zero twist when it receives a button release or a WebSocket disconnect.
`SimplePhoneTeleop` uses each fresh orientation event for tilt and yaw. It calculates yaw from the change
in the phone's heading. The six-axis module also requires fresh gyroscope readings for angular velocity.
Press with the phone at neutral while the sensors are updating. The page rejects a press without a fresh sample.
If no new sample arrives for `input_timeout_s` (0.5 s), the module disengages and publishes a zero twist.
Some browsers stop reporting orientation when the phone is held still. This also ends the drive and the page leaves tracking mode.
A failed velocity publish also disengages control. The module retries failed stops on the next control tick.
After a timeout or publish failure, release the button, return the phone to neutral and press again to resume.

## Subclassing

| Method | Purpose |
|--------|---------|
| `_handle_engage()` | Customize engage/disengage logic |
| `_publish_msg()` | Change output format |

`_handle_engage()` runs under the input lock. `_publish_msg()` runs outside it so a stop can
overtake a stalled drive. Pass the cancellation check to the output stream as in `SimplePhoneTeleop`.

## File Structure

```
phone/
├── phone_teleop_module.py   # Base module
├── phone_extensions.py      # SimplePhoneTeleop
├── blueprints.py
└── web/static/index.html    # Mobile web app
```
