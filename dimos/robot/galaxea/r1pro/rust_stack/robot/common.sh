# shellcheck shell=bash

# Sourced on the robot by r1_rust_on.sh / r1_rust_off.sh; paths follow build_prebuilt.js's staging.
set -euo pipefail
STACK=${R1PRO_RUST_STACK:-$HOME/.dimos/rust_stack}
CURRENT=$STACK/current
DIMOS=$CURRENT/dimos
RUNS=$STACK/runs
# can0's bit rates (nominal / data), as the vendor's start_hdas_r1pro.sh sets them.
CAN0_BITRATE=1000000
CAN0_DBITRATE=5000000
# vendor_setup.sh starts the vendor stack the way this robot boots it.
VENDOR_SETUP=$DIMOS/dimos/robot/galaxea/r1pro/vendor_setup.sh
source "$VENDOR_SETUP"
# Galaxea's URDF in the vendor install, which canfd's gravity feed-forward is computed from.
VENDOR_URDF=${VENDOR_URDF:-$VENDOR_INSTALL/mobiman/share/mobiman/urdf/R1_PRO/urdf/r1_pro.urdf}
# vendor_setup.sh's tmux sessions, in stop order: controllers, then HDAS (the can0 owner), then discovery.
VENDOR_SESSIONS=(mobiman hdas ros_discovery)
# Seconds a vendor pane gets to exit on Ctrl-C (ros2 launch's own SIGINT -> SIGTERM escalation is 5 s + 5 s).
VENDOR_STOP_WAIT_S=${VENDOR_STOP_WAIT_S:-15}
# Seconds a process gets to exit on SIGTERM before the next step (SIGKILL, or abort); raise it on a loaded robot.
TERM_WAIT_S=${TERM_WAIT_S:-5}

log() { echo "[$(date +%H:%M:%S)] $*"; }

# pids of `dimos run` processes, any checkout ([d] keeps pgrep from matching a shell that names the pattern).
dimos_runs() { pgrep -u "$USER" -f '[d]imos run' || true; }

# pids of anything run from a staged tree, this script and its caller excepted (empty, never a failure, under set -e).
staged_procs() {
    local self=$$ pid
    # arg0 under the tree: its python, bin/ and the recorder; a shell running one of its scripts has arg0 bash
    { pgrep -u "$USER" -f "^[^ ]*$(readlink -f "$STACK")/([0-9a-f]+|current)/" || true; } | while read -r pid; do
        [ "$pid" = "$self" ] || [ "$pid" = "$PPID" ] || echo "$pid"
    done
}

# Waits up to $1 seconds for every pid after it to exit; fails if one is still running then.
wait_exit() {
    local seconds=$1
    shift
    [ $# -eq 0 ] || timeout "$seconds" bash -c 'for pid; do tail --pid="$pid" -f /dev/null; done' _ "$@"
}

vendor_up() { tmux has-session -t "=$1" 2>/dev/null; }

# Every descendant pid of $1.
descendants() {
    local child
    for child in $(pgrep -P "$1" || true); do
        echo "$child"
        descendants "$child"
    done
}

# Ctrl-C to every pane of a vendor session, wait for what each pane started to exit, then close the session.
stop_vendor_session() {
    local session=$1 pane pids remaining
    vendor_up "$session" || { log "$session: not running"; return 0; }
    pids=$(tmux list-panes -s -t "=$session" -F '#{pane_pid}')
    for pane in $(tmux list-panes -s -t "=$session" -F '#{session_name}:#{window_index}.#{pane_index}'); do
        tmux send-keys -t "$pane" C-c
    done
    # shellcheck disable=SC2046
    wait_exit "$VENDOR_STOP_WAIT_S" $(for pane in $pids; do descendants "$pane"; done) || true
    remaining=$(for pane in $pids; do descendants "$pane"; done)
    if [ -n "$remaining" ]; then
        log "$session: still running after Ctrl-C: $(ps -o pid=,comm= -p "$(echo $remaining | tr ' ' ,)" | tr '\n' ';'); SIGTERM by pid"
        kill -TERM $remaining 2>/dev/null || true
        # shellcheck disable=SC2086
        wait_exit "$TERM_WAIT_S" $remaining || true
        remaining=$(for pane in $pids; do descendants "$pane"; done)
        [ -n "$remaining" ] && { log "$session: did not stop ($remaining), abort with the rest of the vendor up"; exit 1; }
    fi
    tmux kill-session -t "=$session"
    log "$session: stopped"
}

# can0 as the vendor leaves it: FD, 1M nominal / 5M data, up. HDAS's start script sets it on every boot.
can0_ok() {
    local details
    details=$(ip -details link show can0)
    grep -q 'state UP\|,UP' <<< "$details" && grep -q '<.*FD.*>' <<< "$details" \
        && grep -q "bitrate $CAN0_BITRATE " <<< "$details" && grep -q "dbitrate $CAN0_DBITRATE " <<< "$details"
}

# The vendor's own can0 bring-up, line for line (start_hdas_r1pro.sh): pinmux, transceiver delay compensation, link.
can0_up() {
    sudo busybox devmem 0x0c303018 w 0xc458
    sudo busybox devmem 0x0c303010 w 0xc400
    sudo busybox devmem 0x0c303008 w 0xc458
    sudo busybox devmem 0x0c303000 w 0xc400
    sudo bash -c "echo 0x600 > /sys/devices/platform/bus@0/c310000.mttcan/net/can0/tdc_offset"
    sudo ip link set down can0
    sudo ip link set can0 type can bitrate "$CAN0_BITRATE" sample-point 0.875 dbitrate "$CAN0_DBITRATE" dsample-point 0.875 berr-reporting on fd on restart-ms 100
    sudo ifconfig can0 txqueuelen 65535
    sudo ip link set up can0 mtu 72
}

latest_run() { readlink -f "$RUNS/latest" 2>/dev/null || true; }
