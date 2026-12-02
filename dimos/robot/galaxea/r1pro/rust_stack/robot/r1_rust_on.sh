#!/usr/bin/env bash
# Robot side: r1_rust_on.sh [--shadow (beside the vendor, receive only)] [--transmit] [-- <dimos run args>]; see TEST_PLAN.md.
source "$(dirname "$(readlink -f "$0")")/common.sh"
shadow=false transmit=false run_args=()
while [ $# -gt 0 ]; do
    case "$1" in
        --shadow) shadow=true ;;
        --transmit) transmit=true ;;
        --) shift; run_args=("$@"); break ;;
        *) echo "unknown argument $1 (dimos run tokens go after --)"; exit 2 ;;
    esac
    shift
done
$shadow && transmit=false
depth_tokens=()
if [[ " ${run_args[*]} " == *"R1ProWristDepth=realsense"* ]]; then
    # The wrist D405s' librealsense serials ("left right", from `rs-enumerate-devices`; TEST_PLAN.md 3.4 has robot 0219's).
    read -r left_serial right_serial <<< "${WRIST_REALSENSE_SERIALS:-}"
    [ -n "${right_serial:-}" ] || { echo "R1ProWristDepth=realsense needs WRIST_REALSENSE_SERIALS=\"<left> <right>\", abort"; exit 2; }
    depth_tokens=(--wrist-left-depth.serial-number "$left_serial" --wrist-right-depth.serial-number "$right_serial")
fi

run_dir=$RUNS/$(date +%Y%m%d-%H%M%S)$($shadow && echo _shadow || true)
mkdir -p "$run_dir"
ln -sfn "$run_dir" "$RUNS/latest"
exec > >(tee -a "$run_dir/switch.log") 2>&1
log "=== RUST ON (shadow=$shadow transmit=$transmit) from $(readlink -f "$CURRENT")"
[ -x "$CURRENT/bin/r1pro_canfd" ] || { log "no staged binaries at $CURRENT/bin, abort"; exit 1; }
[ -z "$(dimos_runs)" ] || { log "a dimos run is up (pids $(dimos_runs | tr '\n' ' ')); stop it first, abort"; exit 1; }
cp "$CURRENT/manifest.json" "$run_dir/"

if ! $shadow; then
    # A second transmitter on can0 (WIM's arm node) would fight ours.
    pgrep -x r1pro_wim_node > /dev/null && { log "r1pro_wim_node is on can0, stop it first, abort"; exit 1; }
    for session in "${VENDOR_SESSIONS[@]}"; do
        stop_vendor_session "$session"
    done
    pgrep -x HDAS > /dev/null && { log "HDAS still running, abort"; exit 1; }
    stray=$(pgrep -fa '[r]os2 launch|[_]node --ros-args' || true)
    [ -n "$stray" ] && log "ROS nodes outside the vendor sessions keep running (no HDAS behind them): $stray"
fi

if ! can0_ok; then
    $shadow && { log "can0 is not up in FD 1M/5M and the vendor owns it in shadow mode, abort"; exit 1; }
    log "can0 not as the vendor leaves it, bringing it up the vendor's way"
    can0_up
fi
ip -details link show can0 > "$run_dir/can0_link.txt"
can0_ok || { log "can0 still not FD 1M/5M up, abort"; exit 1; }

# Raw bus capture first, so the blueprint's first frames are in it.
setsid candump -L can0 > "$run_dir/can0.log" 2> "$run_dir/candump.err" < /dev/null &
echo $! > "$run_dir/candump.pid"
log "candump pid $(cat "$run_dir/candump.pid") -> can0.log"

cd "$DIMOS"
tokens=(--daemon --record mcap --record-engine rust --r1procanfd.transmit "$transmit"
    --r1procanfd.frame-log "$run_dir/canfd_frames.log" --r1procanfd.gravity-urdf "$VENDOR_URDF" --r1procanfd.gripper-startup "$($shadow && echo false || echo true)"
    "${depth_tokens[@]}" "${run_args[@]}")
log "R1PRO_RUST_STACK_BIN=$CURRENT/bin dimos run r1pro-rust ${tokens[*]}"
R1PRO_RUST_STACK_BIN=$CURRENT/bin .venv/bin/dimos run r1pro-rust "${tokens[@]}" > "$run_dir/dimos_run.out" 2>&1 < /dev/null \
    || { log "dimos run failed:"; tail -20 "$run_dir/dimos_run.out"; exit 1; }
.venv/bin/dimos status | tee "$run_dir/status.txt"
run_id=$(awk '/Run ID:/ {print $3}' "$run_dir/status.txt")
log_dir=$(awk '/Log:/ {print $2}' "$run_dir/status.txt")
recordings=$(.venv/bin/python -c 'from dimos.constants import RECORDINGS_DIR; print(RECORDINGS_DIR)')
ln -sfn "$log_dir" "$run_dir/logs"
ln -sfn "$recordings/$run_id" "$run_dir/recording"
echo "$run_id" > "$run_dir/run_id"
log "=== RUST ON done: run $run_id; logs -> $run_dir/logs, mcap -> $run_dir/recording/memory.mcap"
