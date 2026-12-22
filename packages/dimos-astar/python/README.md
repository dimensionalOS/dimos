# dimos-astar

The A* search of [DimOS](https://github.com/dimensionalOS/dimos) navigation, the agentic
operating system for generalist robotics. It is one C++ function behind pybind11. It takes a
cost grid as a NumPy array and returns the cheapest path between two cells.

`dimos-navigation` requires this package and wraps the function for its planners. It also
holds the same search in Python, which is slower and runs when the extension is missing.

```python
import numpy as np

from dimos.navigation.go2.replanning_a_star.min_cost_astar_ext import min_cost_astar_cpp

grid = np.zeros((50, 50), dtype=np.int8)  # 0 is free, 100 is an obstacle, -1 is unknown
path = min_cost_astar_cpp(grid, 2, 2, 40, 45)  # [(x, y), ...] from the start to the goal
```

The `dimos-*` packages share the `dimos` import namespace and one version number. This is
the only one with compiled code, so it has a wheel per platform and Python version. It needs
no other `dimos-*` package. Without a wheel for your platform, pip builds it from the source
and needs a C++ compiler.
