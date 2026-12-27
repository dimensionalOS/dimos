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
# sudo's secure_path has no nix, which --build runs: the multi-user and the user profile's
service() { sudo -u user env PATH="/nix/var/nix/profiles/default/bin:/home/user/.nix-profile/bin:/usr/bin:/bin" "$checkout/.venv/bin/python" -m dimos.robot.deeprobotics.m20.controller.service "$@"; }
service --build "$@"
service --imu --build
service "$@" > "$conf/launch.json.new"
mv "$conf/launch.json.new" "$conf/launch.json"
service --imu "$@" > "$conf/imu_launch.json.new"
mv "$conf/imu_launch.json.new" "$conf/imu_launch.json"
install -m 644 "$here/m20-controller.service" /etc/systemd/system/m20-controller.service
install -m 644 "$here/m20-imu.service" /etc/systemd/system/m20-imu.service
systemctl daemon-reload
echo "installed m20-controller.service and m20-imu.service; launch: $(head -c 300 "$conf/launch.json")"
