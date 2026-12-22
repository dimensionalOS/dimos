# dimos-manipulation

How a [DimOS](https://github.com/dimensionalOS/dimos) arm plans and moves. DimOS is the
agentic operating system for generalist robotics. This package plans collision-free motion
(RoboPlan or Drake), solves inverse kinematics (Pink, Pinocchio, Drake), tracks obstacles
from perception, generates grasps, and runs pick and place. It also holds the IK tasks of
the control loop, the skills an agent calls, and a panel in the browser that shows the plan
(Viser).

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-control`, `dimos-perception` and `dimos-mapping`. The drivers of
real arms and their blueprints are in other packages.

- RoboPlan brings GLPK, which is under the GPL-3.0.
- Drake has no wheel for Linux aarch64, and none for macOS on Python 3.10 and 3.11.
  RoboPlan, the default, works there.
- The Viser panel is not installed on Linux aarch64: one of its libraries, embreex, has no
  wheel there.
- `GraspGenXModule` runs the grasp model in a Python environment of its own, which is built
  from the clone of the repository on first use. A wheel holds no model.

See the [documentation](https://docs.dimensional.org/) to get started.
