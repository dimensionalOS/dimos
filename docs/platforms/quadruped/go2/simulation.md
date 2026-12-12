# Unitree Go2 Simulation

Run the full Go2 navigation stack without any hardware: replay recorded sessions or simulate in MuJoCo. Same code, no robot.

See [Setup](/docs/platforms/quadruped/go2/setup.md) for installing dimOS first.

## Try It: No Hardware Needed

```bash
# Replay a recorded Go2 navigation session
# First run downloads ~2.4 GB of LiDAR/video data from LFS
dimos --replay run unitree-go2
```

Opens Rerun 3D visualization. Watch the Go2 map and navigate an office in real time.

## MuJoCo Simulation

```bash
# The installer's default extras include sim.
dimos --simulation run unitree-go2
```

Full navigation stack in MuJoCo: same code, simulated robot.

With the stack viewer disabled, or on Linux with neither an X11 nor a Wayland
display, the simulator runs without its native window. Odometry, lidar and camera
images continue publishing. On Linux the headless simulator uses EGL unless
you set `MUJOCO_GL` to another backend.

```bash
dimos --simulation --viewer none run unitree-go2-basic
```

To select the native window independently, pass
`--go2connection.mujoco.headless=true` or `false` after the blueprint name.
A window requires a working display.

### Visit three points in order

Save this as `patrol.py` and run `python patrol.py` with the same MuJoCo setup.
Use the default scene only. This exercise drives on clear floor without obstacle avoidance.
Each pair is a world X and Y position in meters. The simulator starts near (-1, 1).

```python skip
import math
import time

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.robot.unitree.go2.connection import GO2Connection

points = [(-0.40, 1.00), (-0.30, 1.50), (-0.85, 1.40)]

class Patrol(Module):
    odom: In[PoseStamped]
    cmd_vel: Out[Twist]
    ready_at = None
    index = inside = 0

    async def handle_odom(self, pose: PoseStamped) -> None:
        if self.ready_at is None:
            self.ready_at = pose.ts + 1.0
        if self.index == len(points) or pose.ts < self.ready_at:
            return
        x, y = pose.position.x, pose.position.y
        gx, gy = points[self.index]
        distance = math.hypot(gx - x, gy - y)
        if distance <= (0.14 if self.inside else 0.09):
            self.cmd_vel.publish(Twist())
            self.inside += 1
            if self.inside == 3:
                self.index += 1
                print(f"Arrived {self.index} at {x:.3f}, {y:.3f} target {gx:.3f}, {gy:.3f}", flush=True)
                self.inside = 0
                self.ready_at = pose.ts + 0.35
            return
        self.inside = 0
        angle = math.atan2(gy - y, gx - x) - pose.yaw
        self.cmd_vel.publish(Twist(linear=(0.35 * math.cos(angle), 0.35 * math.sin(angle), 0)))

    @rpc
    def done(self) -> bool:
        return self.index == len(points)

patrol = autoconnect(GO2Connection.blueprint(camera=False, lidar=False), Patrol.blueprint())
patrol = patrol.global_config(simulation="mujoco", viewer="none", robot_model="unitree_go2", n_workers=2)

if __name__ == "__main__":
    app = ModuleCoordinator.build(patrol)
    try:
        controller = app.get_instance(Patrol)
        deadline = time.monotonic() + 20
        while not controller.done():
            if time.monotonic() >= deadline:
                raise TimeoutError("Patrol incomplete")
            time.sleep(0.1)
    finally:
        app.stop()
```

Expect three `Arrived` lines in order. The module keeps a steady approach speed
because small commands can leave the simulated gait short of the goal. It sends
zero velocity within 9 cm and checks that the next two positions stay within 14 cm.
