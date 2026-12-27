#!/usr/bin/env bash
# install.sh [--allow-gains ...] (AOS, root): builds and installs the m20-controller and m20-imu units from the dimos_host checkout; starts nothing.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
checkout=/var/opt/robot/data/dimos_host
conf=/var/opt/robot/data/m20_controller
install -d -o user -g user "$conf"
# the controller's settings: these arguments, saved, or the ones saved last time when none are given
if [ $# -gt 0 ]; then
    printf '%s\n' "$@" > "$conf/args"
elif [ -f "$conf/args" ]; then
    mapfile -t saved < "$conf/args"
    set -- "${saved[@]}"
fi
service() { sudo -u user "$checkout/.venv/bin/python" -m dimos.robot.deeprobotics.m20.controller.service "$@"; }
# builds in the user's login shell, so nix comes from their profile (its output kept out of the launch lines)
build() { sudo -u user -i -- "$checkout/.venv/bin/python" -m dimos.robot.deeprobotics.m20.controller.service --build "$@"; }
# each service's launch line, then its build, then the line in place: a failed build leaves both as they were
service "$@" > "$conf/launch.json.new"
build "$@"
mv "$conf/launch.json.new" "$conf/launch.json"
service --imu "$@" > "$conf/imu_launch.json.new"
build --imu
mv "$conf/imu_launch.json.new" "$conf/imu_launch.json"
install -m 644 "$here/m20-controller.service" /etc/systemd/system/m20-controller.service
install -m 644 "$here/m20-imu.service" /etc/systemd/system/m20-imu.service
systemctl daemon-reload
echo "installed m20-controller.service and m20-imu.service; launch: $(head -c 300 "$conf/launch.json")"
