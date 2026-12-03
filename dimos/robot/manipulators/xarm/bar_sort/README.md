# Bar sorting on the bench xArm6

A code-as-policy loop: it picks protein bars off the counter and sorts them into
two wire baskets by type (brand). No agent runs in the loop; the code is improved
between runs from its logs.

## Run

```bash
dimos/robot/manipulators/xarm/bar_sort/start.sh      # dimos run xarm6-bar-sort + fixed obstacles
PYTHONPATH=$PWD .venv/bin/python -m dimos.robot.manipulators.xarm.bar_sort.policy --max 40
dimos/robot/manipulators/xarm/bar_sort/stop.sh
```

`--dry` plans every move without moving the arm.

Run data lives outside the repo in `$BAR_SORT_DATA` (default `~/barsort_xarm6`):
`rows.json` (which slots are filled, kept across runs), `results.tsv` (one line
per cycle), `runs/<time>/` (photos and the log of each run), `logs/`, and `.env`
with the picker's `ANTHROPIC_API_KEY`.

## Files

| File | What it does |
|------|--------------|
| `policy.py` | One cycle: look, choose a bar, grasp, carry, place; nudges. |
| `run.py` | The run loop around it: cycles, stops, `results.tsv`. |
| `config.py` | The numbers (heights, speeds, limits) and pure helpers such as angled grasps. |
| `picker.py` | Asks Claude for up to 4 bars on a gridded photo (two ends and a type each). |
| `detect.py` | Depth checks: one bar, finger clearance, the floor. |
| `scene.py` | Fixed obstacles of the bench: wall, table, rods, the basket walls. |
| `cap.py` | One colour photo with a world-frame point per pixel. |

## How a cycle goes

1. Photo from the look pose; the picker names candidate bars.
2. Depth checks each candidate: one bar, its length, where the fingers land. On
   the counter both sides must be at least 7 mm below the bar's top. Straight
   grasps first, then grasps at an angle to the bar, always on the bar's body.
3. Plan-only reach check, with the target and stale map points cut out.
4. Grasp; the bar is attached to the planner on the TCP and rides out of the map.
5. Carry and place into the basket for its type; two types get a basket each.
