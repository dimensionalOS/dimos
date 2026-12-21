# dimos-imitation

Imitation learning for [DimOS](https://github.com/dimensionalOS/dimos), the agentic
operating system for generalist robotics. Record demonstrations of an arm as episodes,
check and prepare them as a dataset (`dimos imitation prepare`, `inspect`), and run a
trained policy on the arm. `dimos imitation control` marks episodes and starts a policy
from the terminal.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-control` and `dimos-manipulation`. The blueprints that record a
real arm are in the package of that arm.

- HDF5 datasets are written by this package.
- LeRobot datasets, training and policies run in a Python environment of their own, with
  LeRobot and its PyTorch. It is built on first use from `packages/dimos-imitation/native_python/lerobot` in the
  clone of the repository, so a wheel holds none of it.

See the [documentation](https://docs.dimensional.org/) to get started.
