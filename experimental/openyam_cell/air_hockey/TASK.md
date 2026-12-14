# Task: hit the air hockey puck

Arm 129 picks up the air hockey mallet by its knob and strikes the puck with it, as in a
real game: the mallet slides on the table and sends the puck toward the far end.

## Setup (prepared 2026-12-13)

- **The pieces:** a blue puck (about 6.4 cm across) and a red mallet with a knob on top
  (about 9.5 cm across). They sit on the table beside the ChArUco board; don't move the
  board.
- **Reach:** to keep the mallet upright, the gripper holds the knob from straight above.
  Pointing straight down, the arm reaches only about 0.50 m from its base at table height,
  so:
  - put the **puck within about 0.40 m** of the base, e.g. 0.37 m out and 20 deg to the
    right, around (0.35, −0.13);
  - put the **mallet within about 0.45 m**, e.g. around (0.30, −0.27), clear of the board.

  At (0.53, −0.16) and (0.39, −0.40), where they were, the grasp and the end of the strike
  are out of reach.
- **The mallet's height** (the knob's top above the table) is needed for the grasp. With
  one camera it is only a guess; measure it with a ruler, or from a second view.
- **SAM 3 prompts:** "blue disc" and "red object" find the two (0.93 and 0.95);
  "air hockey puck", "mallet" and "striker" find nothing.

## Scripted baseline

[`air_hockey.py`](air_hockey.py) does the whole task through the robot API. It checks
every pose with the planner first and moves nothing without `--go`:

```bash
python experimental/openyam_cell/air_hockey/air_hockey.py
python experimental/openyam_cell/air_hockey/air_hockey.py --mallet-height 0.06 --go
```

1. Open the gripper, go above the mallet, straight down onto the knob, close.
2. Lift, go behind the puck (on the line from the base through the puck) and lower the
   mallet to 3 mm above the table.
3. Strike: a straight-line move through the puck to 7 cm past it, as a contact move.
4. Lift, put the mallet back where it was, let go, go home.

The strike runs at the planner's straight-line speed (half the joint limits, 2 rad/s²
acceleration), a firm push rather than a slap. If the puck barely moves, run the harness
with `--manipulationmodule.linear-speed-scale 1.0`.

## For the agent

```bash
python experimental/openyam_cell/agent.py task "There is an air hockey puck (blue disc) and \
a mallet (red, with a knob on top) on the table. Pick up the mallet by its knob, gripper \
pointing straight down so the mallet stays upright, and hit the puck with it as in a real \
air hockey game: slide the mallet along the table, just off it, from behind the puck \
straight through it so the puck shoots away from you toward the far end of the table. \
Then put the mallet back where it was, let go and go home. Measure both from two views \
before touching anything; SAM 3 finds them as 'blue disc' and 'red object'. Make the \
strike a contact move."
```
