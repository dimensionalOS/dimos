#!/bin/bash
# Stop xarm6-bar-sort and the native processes it started.
pkill -INT -f "bin/dimos ru[n]"; sleep 7
pkill -KILL -f "bin/dimos ru[n]|realsense_nativ[e]|voxel_ray_tracin[g]"; sleep 2
pgrep -f "bin/dimos ru[n]|realsense_nativ[e]" && echo still-running || echo stopped
