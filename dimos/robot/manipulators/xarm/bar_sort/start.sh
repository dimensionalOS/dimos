#!/bin/bash
# Start xarm6-bar-sort on the bench xArm6 and add the fixed obstacles (scene.py).
# Run data and logs go to $BAR_SORT_DATA (default ~/barsort_xarm6).
set -u
REPO=$(cd "$(dirname "$0")/../../../../.." && pwd)
DATA=${BAR_SORT_DATA:-$HOME/barsort_xarm6}
cd "$REPO"
export PATH=$REPO/.venv/bin:$PATH PYTHONPATH=$REPO URDFMANAGERPOINTCLEARING__PADDING_M=${PAD:-0.03}
mkdir -p "$DATA/logs"
# setsid: the run survives the shell that started it
# Records the camera (colour, depth), joint states, joint and gripper commands and TF of the session to
# recordings/<run-id>/memory.db; BAR_SORT_RECORD=0 turns it off (RECORD itself is a dimos setting)
REC=()
[ "${BAR_SORT_RECORD:-1}" = 1 ] && REC=(--record --record-topics "${RECORD_TOPICS:-color_image,depth_image,camera_info,coordinator_joint_state,coordinator_joint_command,tf}")
setsid nohup dimos "${REC[@]}" run xarm6-bar-sort --xarmconnection.ip "${XARM_IP:-192.168.1.210}" > "$DATA/logs/run.log" 2>&1 < /dev/null & disown
for _ in $(seq 90); do grep -q "Blueprint started" "$DATA/logs/run.log" 2>/dev/null && break; sleep 1; done
sleep 6; python -m dimos.robot.manipulators.xarm.bar_sort.scene
grep -E "\[err\]|Traceback" "$DATA/logs/run.log" | grep -v "has not reported" | tail -3
