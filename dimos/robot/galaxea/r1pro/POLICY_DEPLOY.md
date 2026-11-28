# R1 Pro policy deployment (`r1pro-policy`)

**No hardware commissioning has been performed.** A passing CPU/simulator test
is not authorization to enable motion. Review the [R1 Pro safety checklist](../../../../docs/platforms/safety/r1pro.md)
and [SYSID.md](https://github.com/dimensionalOS/dimos/blob/5fe97f70d2c7d54182ce50882f61130bab433525/dimos/robot/galaxea/r1pro/SYSID.md)
(the companion SysID branch). Use the robot's physical E-stop, a trained spotter,
a clear level area, no payload, and one authorized command producer. Follow the
vendor restart procedure after a physical E-stop. Never rely on software to
contain a collision, tip, or runaway. Do not run navigation, vendor VR teleop,
another DimOS graph, or other ROS command publishers alongside this graph.

## Set up and record

1. On the robot host, use the DimOS environment with CPU `onnxruntime`, the
   ROS 2/vendor environment (`rclpy`, `hdas_msg`, matching `ROS_DOMAIN_ID` and
   clock configuration), and the R1 Pro URDF cache. Start the approved vendor
   feedback/tracking stack separately. `boot_vendor_stack` is **off** by default.
   Verify vendor joint naming and signs, jaw availability, and mutually aligned
   chassis/root/IMU axes with non-actuating checks before authorizing motion.
2. Set `R1PRO_POLICY_ONNX` to the reviewed absolute checkpoint path (no implicit
   checkpoint); record its SHA-256. The CPU actor checks the `state_history`
   `[N,10,60]` and `urr_goal` `[N,60]` ABI and both `[N,21]` float32 outputs.
   Neither MuJoCo nor its assets are needed to launch the real graph. Use the
   pinned run45 asset bundle and CPU ONNX on a separate machine for parity/replay.
3. Use an isolated Zenoh domain/discovery address; any local input client must
   use the same values. Keep WebXR on the trusted network and configure the
   HTTPS endpoint/certificate before connecting the headset. Start recording
   before engaging and check that the recorder is ready. Example (replace the
   checkpoint path and run ID):

   ```sh
   export R1PRO_POLICY_ONNX=/absolute/path/r1pro_run54_fix_ema005_clr1e4_10000u.onnx
   export DIMOS_RUN_ID=r1pro-policy-stage1-001
   CUDA_VISIBLE_DEVICES='' dimos --record mcap --record-engine rust \
     --zenoh-domain r1pro-real-policy --zenoh-scout-addr 239.77.38.97:17697 \
     --record-topics r1pro_diagnostics,r1pro_position_command,r1pro_velocity_command,joint_state,odometry,imu_chassis,controller_pair,wrist_targets \
     run r1pro-policy --r1proconnection.diagnostic-tap=true
   ```

   The diagnostic tap is opt-in; it adds asynchronous raw ROS RX and vendor TX
   events. TX means host publication, not motor acknowledgement. Leave post-roll,
   stop recording cleanly, and verify the reported `memory.mcap` contains feedback,
   input, and requested vs. vendor TX (including zero/hold on withdrawal). Check
   acquisition age, `seq` gaps, tracking error, drift, and tick cadence. Record
   Git SHA, checkpoint hash, firmware, payload/posture, stage, and abort reason.

## Admission and stop contract

- 50 Hz coordinator, no idle actuator messages. Real upper-body feedback is an
  18-position/velocity sample stamped at the oldest of the three ROS segments;
  malformed segments cannot refresh it. Joint state, wheel odometry and chassis
  IMU are independently acquired: age at most 150 ms each, at most 100 ms
  inter-source skew, a new joint acquisition for each inference. These are
  source times, not bus receipt times. The stock connection also expects base
  and jaw feedback to initialize; the jaw channels have separate feedback/fault
  gates. No velocity-only base position is synthesized.
- The chassis gyro reports root-local rad/s: the pinned vendor URDF and run45
  scene both use zero rotation from `base_link` to `imu_chassis_link`, so the
  three axes pass through unchanged. Check the actual driver's frame and signs
  before live operation. Wheel odom supplies the local relative root pose, not
  global localization or IMU tilt; its planar twist is not the hardware gyro.
  Wrist FK matches the run45 `left_wrist`/`right_wrist` sites, not the finger tips.
- Engage via fresh WebXR release then dual grip, or a fresh typed `wrist_targets`
  `PoseArray` (`[left, right]`, metres and unit quaternions, header in the
  `odometry.frame_id`, normally `odom`, and a fresh Unix stamp). Keep sending
  fresh targets to retain authority. A programmatic sender owns its active
  session; do not run it alongside a competing WebXR operator. Trigger inputs
  go to the two dedicated jaw tasks and are only routed with an admitted policy
  command. Disconnect/timeout does not count as a physical grip release.
- A stale required stream, invalid frame/output, inference overrun, or release
  withdraws policy intent and history. Software `ControlCoordinator.set_estop`
  stops new publications, clears intent, and does not resume on clear: re-send
  a post-clear target or release and re-grip. The connection's normal deadman
  requests zero chassis speed and measured arm hold after accepted commands
  stop (100 ms configured timeout, not measured stop latency). An already sent
  transport/ROS packet cannot be recalled; delayed connection inputs are age
  checked, not a hardware-level E-stop fence. Confirm zero motion after any stop.
- Admitted commands are unchanged: no clipping, interpolation, or gain/observation
  amplification. The chassis uses the declared native speed limits; absolute
  arm targets have a 0.5 rad sanity margin outside nominal position limits plus
  a 0.75 rad maximum offset from measurement (reject the whole inference if any
  axis fails). The margin is not an expanded safe physical workspace. The OEM
  tracker still enforces its own behavior and tracking speed. A Run54 offline
  static-reference case at the bundle home posture was rejected on the measured
  position-offset guard; do not relax the guard to make a stage pass.

## Commission in four stages

Review the MCAP and get operator sign-off after **each** stage. Run the stage
with recorded or simulated feedback first. Set site-specific acceptance criteria
for maximum permitted base speed/drift, joint tracking error, and stop behavior;
verify independent site/vendor safeties. A stationary wrist target is **not** a
zero base command. For stages 1–2 use an independently verified chassis inhibit
approved by the robot operator; if unavailable, stay offline. Do not clamp or
rewrite the learned action to enforce a stage. Abort on unexpected motion,
repeated rejections, time jumps, stale feedback, or loss of stop authority.

| Stage | Trial and exit check |
| --- | --- |
| 1. Static hold | Anchor both wrist goals at the measured pose. Start with brief holds; compare demanded PD positions and twist with measured motion, check startup and release, and rehearse E-stop/re-arm. |
| 2. In-place wrist tracking | Keep the chassis inhibited. Try small motions one wrist at a time, then both. Verify axes, tracking, clearance, jaw isolation, and withdrawal under input loss. |
| 3. Slow holonomic | Only after review, remove the chassis inhibit in a clear area. Use small references, one direction at a time (forward, lateral, yaw), then combine; check native signs, odometric drift, speed and stop distance against the approved envelope. |
| 4. Full teleop | Expand workspace/speeds gradually after another review. Check coupled base/upper-body motion, operator release/regrip and stop under load appropriate to the separately approved envelope. |
