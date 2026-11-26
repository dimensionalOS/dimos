#!/usr/bin/env bash
# r1_rust_on.sh [--shadow] [--transmit] [-- <dimos run tokens>]  (robot side; staged by build_prebuilt.js stage)
#   default     stop the vendor stack (mobiman, HDAS, discovery), check can0, start r1pro-rust from the prebuilt binaries
#   --shadow    leave the vendor up; ours runs beside it receive-only (transmit forced off), joining the running
#               gripper controller instead of replaying its startup
#   --transmit  let the canfd module send its commands on can0 (otherwise they are only logged)
# Every run records into $RUNS/<time>/: can0.log (candump -L), canfd_frames.log (every frame the canfd module sent
# or, without --transmit, would have sent; interface "shadow"), the dimos log dir and its memory.mcap, and this log.
# Back to vendor: r1_rust_off.sh.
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
tokens=(--daemon --record mcap --record-engine rust -o "r1procanfd.transmit=$transmit"
    -o "r1procanfd.frame_log=$run_dir/canfd_frames.log" -o "r1procanfd.gripper_startup=$($shadow && echo false || echo true)"
    "${run_args[@]}")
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
