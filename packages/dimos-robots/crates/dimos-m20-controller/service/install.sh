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
# from the checkout, whose .env (BUILD_NATIVE, ...) dimos reads from the working directory
cd "$checkout"
service() { sudo -u user "$checkout/.venv/bin/python" -m dimos.robot.deeprobotics.m20.controller.service "$@"; }
# builds in the user's login shell so nix comes from their profile; arguments passed apart, so empty ones survive
build() { sudo -u user bash -lc 'cd "$0" && exec "$@"' "$checkout" "$checkout/.venv/bin/python" -m dimos.robot.deeprobotics.m20.controller.service --build "$@"; }
results=("$checkout/packages/dimos-robots/crates/dimos-m20-controller/result" "$checkout/packages/dimos-hardware/crates/dimos-yesense-imu/result")
before=()
for result in "${results[@]}"; do before+=("$(readlink "$result" || true)"); done
# a failed build puts both binaries back as they were, so each service's binary and launch line still agree
restore() {
    for index in "${!results[@]}"; do
        [ -z "${before[$index]}" ] || sudo -u user ln -sfn "${before[$index]}" "${results[$index]}"
    done
}
service "$@" > "$conf/launch.json.new"
service --imu "$@" > "$conf/imu_launch.json.new"
build "$@" && build --imu || { restore; exit 1; }
mv "$conf/launch.json.new" "$conf/launch.json"
mv "$conf/imu_launch.json.new" "$conf/imu_launch.json"
install -m 644 "$here/m20-controller.service" /etc/systemd/system/m20-controller.service
install -m 644 "$here/m20-imu.service" /etc/systemd/system/m20-imu.service
systemctl daemon-reload
echo "installed m20-controller.service and m20-imu.service; launch: $(head -c 300 "$conf/launch.json")"
