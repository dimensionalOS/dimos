#!/usr/bin/env bash
# r1_rust_off.sh  (robot side): stop r1pro-rust and its can0 capture, then start the vendor stack the way this robot
# boots it (vendor_setup.sh: ros_discovery, hdas, mobiman in tmux). A shadow run leaves the vendor as it was.
source "$(dirname "$(readlink -f "$0")")/common.sh"
run_dir=$(latest_run)
[ -n "$run_dir" ] && exec > >(tee -a "$run_dir/switch.log") 2>&1
log "=== RUST OFF (run dir ${run_dir:-none})"
cd "$DIMOS"
if [ -n "$(dimos_runs)" ]; then
    .venv/bin/dimos stop || log "dimos stop failed"
    for _ in $(seq "$VENDOR_STOP_WAIT_S"); do
        [ -z "$(dimos_runs)" ] && break
        sleep 1
    done
    [ -z "$(dimos_runs)" ] || { log "dimos run still up ($(dimos_runs | tr '\n' ' ')), vendor NOT started, abort"; exit 1; }
    log "dimos run stopped"
fi
# Whatever outlived the run (a module's child, the gateway Desktop started from this tree): SIGTERM by pid, then SIGKILL.
left=$(staged_procs)
if [ -n "$left" ]; then
    log "still running from the staged tree: $(ps -o pid=,args= -p "$(echo $left | tr ' ' ,)" | cut -c1-120 | tr '\n' ';'); SIGTERM"
    kill -TERM $left 2>/dev/null || true
    for _ in 1 2 3 4 5; do
        [ -z "$(staged_procs)" ] && break
        sleep 1
    done
    left=$(staged_procs)
    [ -n "$left" ] && { log "SIGKILL $left"; kill -KILL $left 2>/dev/null || true; }
fi
if [ -n "$run_dir" ] && [ -f "$run_dir/candump.pid" ]; then
    kill -INT "$(cat "$run_dir/candump.pid")" 2>/dev/null && log "candump stopped ($(wc -l < "$run_dir/can0.log") frames)"
    rm -f "$run_dir/candump.pid"
fi
bash "$VENDOR_SETUP"
for session in "${VENDOR_SESSIONS[@]}"; do
    vendor_up "$session" || { log "vendor session $session did not start"; exit 1; }
done
log "=== RUST OFF done: vendor sessions up (mobiman starts 10-14 s after hdas, as at boot)"
