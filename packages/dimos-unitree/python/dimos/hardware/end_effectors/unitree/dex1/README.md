# Unitree Dex1-1

`Dex1` speaks the official `unitreerobotics/dex1_1_service` DDS protocol. The
vendor service owns the serial devices and startup calibration; DimOS does not
open a serial port or run another motor service. Enable the vendor's
`dex1_gripper.service` using its `setup_autostart.sh` and select the DDS interface
in `Dex1.blueprint(side="left", network_interface="eth0")`.

Install the `dds` and `scene` extras. Linux ARM64 requires Python 3.11+
and `usd-core>=26.11` for hardware USD schemas. SONIC's JetPack 5 installer sets
up a separate Python 3.11 environment and pins its compatible CUDA runtime.

| Stream | Meaning |
| --- | --- |
| `gripper_command` | `Float32` opening: 0 closed, 1 open, within configured motor bounds |
| `position_command` | One `JointState` position named `<source>/finger_1`, in meters |
| `joint_state` | Two modeled finger positions/velocities, meters and meters/second |
| `motor_state` | Actual output-shaft position/velocity/torque from the service |
| `hardware_file_request/files` | Standard `HardwareModule` model and asset exchange |

The service already removes the 25:1 motor reduction. Commands default to the
hardware-tested output-shaft interval 0.5..5.4 radians, with 3 rad/s target rate
limiting, kp=5 and kd=0.05. The nominal full stroke is 322 degrees. Conversion
to finger coordinates interpolates the endpoints in Unitree's G1 description;
it is not an independently measured jaw aperture. Configure calibration
explicitly before using a different closed endpoint.

A missing command or stale received feedback removes all commanded effort.
The official service ignores the DDS mode field; its own subscriber timeout
then selects brake mode. Receiving DDS samples does **not** prove fresh serial
feedback or absence of a motor fault. `dex1_status()` leaves `motor_fault` and
`serial_feedback_age_s` unknown because the vendor message carries neither.

`set_estop(True)` latches zero effort and rejects subsequent targets until a
stack restart; `set_estop(False)` cannot clear the latch. This does not diagnose
or reset a motor-side protection fault. A later physical session showed a hand
stop responding after about twelve seconds of sustained contact torque. The
cause is unconfirmed. The driver now limits the requested proportional torque
to 2 Nm by default using measured shaft position and kp. This does not measure
contact force or cap the damping term. Sustained contact with this revision
still needs hardware validation.

The packaged USD
has two coupled prismatic fingers and no free root. Mount it on a body or use
a fixed-world joint in a standalone fixture. Simulation limits and masses come
from the pinned Unitree G1 description; drive gains are not identified hardware
dynamics. Rebuild the USD mesh layers and bare-wrist data using
`bin/hardware/g1/build-dex1-model.py` and the vendor revision in
`assets/provenance.json`. The model assets retain Unitree's BSD license.

Hardware validation used upstream service revision
`ced3216290bb22dae356213993786beeaa7143ab` with explicit initialization of all
serial command fields. Both hands completed six open/close cycles with zero
reported motor faults after the left cable was reconnected. That initialization
defect is confirmed in source; its contribution to the earlier motor fault was
not isolated. The vendor patch still requires upstream integration.
