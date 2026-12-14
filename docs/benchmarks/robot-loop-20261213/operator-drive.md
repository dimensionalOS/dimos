# Walking to an action and sharing the routine

## What changes during drive

On G1 in the interactive kitchen simulation, GlobalMocap can track two
ankles in addition to the torso and wrists. The existing motor owner
still samples a bounded Twist, integrates the planar anchor and expires
the input. The first steady ticks capture stance from forward kinematics.
A swing entering the model's lookahead gets a world landing near the
middle of its support phase. The wrist pair and torso shift together to
unload the other leg. A landing already shown to the model stays fixed
under small steering corrections.

Changing direction invalidates those landings immediately. The next
stride plan waits for one step period of neutral input. During turns
outside the tested range, reversals, small inputs or mixed driving, the
tracker retains its original three-point drive. The anchor keeps moving
on the very first valid input and stops integrating on release. There is
no queue of velocity commands. Headset tracking, loaded trajectories,
an interrupted grasp, real hardware and other policy choices do not
enable this preview.

```sh
pytest -q dimos/control/holosoma/test_reference.py \
  dimos/robot/unitree/g1/test_holosoma_coordinator.py \
  dimos/robot/unitree/g1/test_tin_actions.py
```

These tests check lookahead continuity, input authority, FK, keypoint
reporting, calibrated three-point mode, takeover and stop. A physically
realized landing can differ from its reference.

## Development evidence

A local physics replay fed the recorded `cmd_vel` stream from trial
`ceac` to G1Dex1MotorCoordinator. It used the existing apartment plant
with small totes, GlobalMocap, the body and both hands, a scripted clock
and in-process transports. The simulator ran 500 solves and
50 controller ticks per simulated second. It included neither rendering nor network
delay. This comparison used a local diagnostic harness and the existing
gait and path measures. It is separate from the maintained tote
autoresearch scores.

Initial pose (0.12, 0.08, 0.79) m, heading 180 degrees, Gaussian joint
perturbation 0.001 rad, seed 55. The operator held S, E, W and A for
about 1.42, 4.75, 8.42 and 6.28 s with a pause after each. The command
limits gave 0.20 m/s and 0.25 rad/s. Score the interval from 3.6 s through
the end of the 31.5 s replay. Use the same solver, tracker and controller
for both variants. The originals are from the three-point controller
before the walking change. The comparison uses `f5b91a96e9`.

| Measurement | Original | Steady strides |
| --- | ---: | ---: |
| Clear steps, left / right | 2 / 3 | 17 / 16 |
| Slip summed over both feet | 1,353 mm | 384 mm |
| Forward leg only, slip left / right | 332 / 359 mm | 44 / 46 mm |
| Torso jerk RMS, 50 Hz | 99 m/s³ | 64 m/s³ |
| Torso jerk RMS after 6 Hz filtering | 36 m/s³ | 25 m/s³ |
| Peak torso jerk | 906 m/s³ | 307 m/s³ |
| Peak force during detected landings | 646 N | 371 N |
| Time with neither foot carrying 10 N | 0 ms | 0 ms |
| Final XY error from the nominal approach | 16 mm | 19 mm |
| Longest pelvis displacement within 0.5 s of release | 41 mm | 45 mm |

A clear step requires stance, at least 80 ms below 10 N, at least
15 mm of clearance and a return to support. Slip integrates tangential
contact speed on supported intervals. The observer included the entire
unloaded walk in the measurement window. Jerk is the norm of the third
finite difference of measured torso position divided by the cubed
sample period. Filtering uses the existing zero-phase path metric.
The camera comparison cuts the last 1.3 s of idle time, so cumulative
averages there differ slightly.

An early plan kept stale landings through a full reversal, with 402 ms
of lost support in one stress sequence. Filtering the input instead
changed the endpoint by over 20 cm on short taps. Both were rejected.
After the changes above, four fresh reversal schedules at initial joint
seed 158 had no loss of support. The following comparison uses the same
source with ankle generation disabled or enabled. These are exploratory
tests. Each schedule pairs opposite commands, sometimes with a short
pause, followed by rest.

| Schedule | Clear steps | Slip, mm | Torso jerk RMS, m/s³ | Largest displacement after release, mm |
| --- | ---: | ---: | ---: | ---: |
| 74 | 1 → 8 | 519 → 536 | 77 → 85 | 26 → 35 |
| 75 | 1 → 4 | 492 → 673 | 75 → 81 | 50 → 72 |
| 76 | 0 → 4 | 545 → 478 | 73 → 74 | 30 → 84 |
| 77 | 0 → 7 | 377 → 374 | 70 → 79 | 48 → 38 |

Short reversals remain rough. On these four trials the reference anchor
stopped advancing on release but measured body sway sometimes increased.
Neither the steady-drive results nor the test fixture establish a safe
real-robot stopping distance.

## Browser and agent boundary

Follow [the kitchen instructions](/docs/benchmarks/robot-loop-20261213/context-actions.md#two-work-areas-in-one-room).
Use the wheel and lock at `2c5939b3ae` to seal the operator bundle. The
ordinary CLI accepts another module alongside the blueprint. For the
agent check, use a local MCP server in this simulator run.

```sh
dimos --transport zenoh --viewer none --listen-host 127.0.0.1 --dtop \
  run unitree-g1-sonic-wbc mcp-server \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=tote_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]' \
  --main-controlcoordinator.tote-action-bundle="$WORK/operator.zip"
```

In Spatial Desktop `6eece88`, choose Room, arm input, drive to the
long edge and face the two tins. Watch the stance and action prompt.
Build [Clear the tins](/docs/benchmarks/robot-loop-20261213/context-actions.md#clear-the-tins-on-the-long-edge)
if this workspace has no copy yet. The code below requests one run
through the same skills the dimOS agent sees. Execute it only when
ready for motion in the selected simulator.

```python
from dimos.agents.mcp.mcp_adapter import McpAdapter
from dimos.core.run_registry import list_runs
import json

run, = list_runs(alive_only=True)
assert run.mcp_url and "backend=mujoco" in run.original_argv
mcp = McpAdapter.from_run_entry(run, timeout=4)

def menu():
    reply = mcp.call_tool("list_actions", {})
    if reply.get("isError"):
        raise RuntimeError(reply["content"][0]["text"])
    return json.loads(reply["content"][0]["text"])

state = menu()
routine, = [r for r in state["routines"] if r["name"] == "Clear the tins"]
context = state["context"]
assert context["source"] == "simulator_truth"
assert [s["verb"] for s in routine["steps"]] == ["approach", "slide", "slide", "step_back"]
assert any(o["verb"] == "approach" and o["target"] == "tins" and not o["reason"]
           for o in context["offers"])
result = mcp.call_tool("run_routine", {
    "routine_id": routine["id"],
    "revision": context["revision"],
    "targets": ["tins", "tin_1", "tin_2", "tins"],
})
if result.get("isError"):
    raise RuntimeError(result["content"][0]["text"])
run_id = result["content"][0]["text"]
print(run_id)
```

Inspect the run through the Actions tab or by repeating this observation.

```python
current = menu()["run"]
if current is None or current["id"] != run_id:
    raise RuntimeError("The current run changed. Inspect the event log before retrying.")
print(current["step"], current["state"], current["detail"])
```

To interrupt the matching run use Cancel or
`mcp.call_tool("cancel_run", {"run_id": run_id})`. An accepted request
does not establish a successful physical result. Inspect the final
state, any blocked offer and the observed object positions before
starting another motion.

## Installed results and limits

- Run `3c6f` at `f5b91a96e9` used Playwright browser key and pointer events.
  R marked a 119 s episode with 1,185 frames per camera. After the walk
  the first approach failed. The pelvis was 754.1 mm along the table
  frame depth axis near the check and settled near 751 mm. The permitted
  band ends at 753 mm. No tin moved on that failure. Reset stance followed
  by another operator request completed all four steps. The red stop
  during a subsequent keyboard drive disarmed the UI, latched the motor
  fault and cleared the velocity command.
- At `2c5939b3ae` the approach holds the endpoint for 850 ms before
  checking the same reach limits. In run `4ea5`, after keyboard driving
  in Desktop, the loopback MCP client found seven saved routines.
  Requesting a routine against the revision from the other work area
  failed before starting a run. With a fresh listing the client started
  `Clear the tins`. The client and Desktop showed the same run and all
  four steps completed. The tins moved outwards by 111.5 mm and 96.9 mm.
  Final depth of the pelvis was 1.021 m after backing away.
- These tests use privileged simulator observations. They cover MCP
  execution and browser controls. Natural-language policy selection,
  new headset controls, changed floor heights, onboard perception and
  physical deployment are untested. The wheel used existing locally
  installed dependencies, staged assets and a local build of the mapper.
