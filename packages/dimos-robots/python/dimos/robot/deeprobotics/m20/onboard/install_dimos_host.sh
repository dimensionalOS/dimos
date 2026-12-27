#!/usr/bin/env bash
# Usage (on GOS, from the root's checkout): install_dimos_host.sh [aos|nos|gos ...] (default aos nos); a Host only runs its own revision, so each gets this checkout, uncommitted changes too.
set -euo pipefail

src="${DIMOS_CHECKOUT:-$(git -C "$(dirname "$0")" rev-parse --show-toplevel 2>/dev/null || echo "$HOME/dimos")}"
# GOS builds the venv here once and rsyncs it (with uv and its Python) to the boards at the same path, so its absolute paths hold
dest=/var/opt/robot/data/dimos_host
boards=("$@")
[ ${#boards[@]} -gt 0 ] || boards=(aos nos)
# dimSLAM runs on NOS, so the GOS Host gets every core.
gos_cpus=0-7
sudo_pass="${M20_SUDO_PASS-}"
[ -n "$sudo_pass" ] || sudo_pass="'"

# ssh-ip robot-LAN-listen-ip (- for none) lidar-network-listen connect tags cpus port [rust-mode port]
board_config() {
    # AOS's robot-LAN link is a ~5 MB/s USB adapter, so AOS links over the lidar network to NOS:7448 and NOS to GOS:7447
    case "$1" in
        aos) echo "10.21.31.103 - tcp/10.21.33.103:7447 tcp/10.21.33.106:7448 board=aos,m20,lidar,imu,ecan,camera 1-3 7447" ;;
        nos) echo "10.21.31.106 10.21.31.106 tcp/10.21.33.106:7448 tcp/10.21.31.104:7447 board=nos,m20 0-3 7448 7447" ;;
        gos) echo "local 10.21.31.104 - - board=gos,m20 $gos_cpus 7447" ;;
        *) echo "unknown board $1" >&2; return 1 ;;
    esac
}

stage() {
    echo "== staging $(git -C "$src" rev-parse --short HEAD) + uncommitted changes at GOS:$dest"
    sudo install -d -o "$USER" -g "$USER" "$dest"
    cd "$dest"
    [ -d .git ] || git init -q
    # Revisions hashed without --full-index carry short blob ids, so short ids match the root's length.
    git config core.abbrev "$(($(git -C "$src" rev-parse --short HEAD | wc -c) - 1))"
    git -c core.hooksPath=/dev/null fetch -q "$src" HEAD
    # LFS assets stay pointers: dimos fetches the data it needs on first use.
    GIT_LFS_SKIP_SMUDGE=1 git -c advice.detachedHead=false checkout -q --force --detach FETCH_HEAD
    # The robot's meshes are the exception: the controller serves them to viewers as-is, and a pointer would not render.
    meshes=packages/dimos-robots/python/dimos/robot/deeprobotics/m20/assets/meshes
    git -C "$src" lfs pull --include="$meshes/*"
    if grep -rlq '^version https://git-lfs' "$src/$meshes"; then
        echo "the M20 meshes in $src/$meshes are still LFS pointers; run 'git lfs pull' there" >&2
        return 1
    fi
    rsync -a --delete "$src/$meshes/" "$dest/$meshes/"
    # Without git-lfs here, the real meshes would show up as changed binaries and give this copy another revision than GOS.
    git ls-files -z -- "$meshes" | xargs -0 git update-index --assume-unchanged
    git -C "$src" diff HEAD --binary > "$dest/.gos_uncommitted.patch"
    [ ! -s "$dest/.gos_uncommitted.patch" ] || git apply "$dest/.gos_uncommitted.patch"
    rm -f "$dest/.gos_uncommitted.patch"
    # dimos-robots and what it requires is all `dimos host` and native-module launching need; no extras, no dev
    # groups. The whole workspace would also bring the SDK of Unitree, whose pyaudio has to be compiled.
    UV_CACHE_DIR="$dest/.uv-cache" nice -n 15 "$HOME/.local/bin/uv" sync --frozen --package dimos-robots --no-dev --no-default-groups --link-mode=copy
    rm -rf "$dest/.uv-cache"
    echo "staged revision: $(cd "$dest" && .venv/bin/python -c 'from dimos.hosted.machine import code_revision; print(code_revision())')"
}

install_board() {
    local name="$1" ip lan_ip lidar_listen connect tags cpus port router_port
    read -r ip lan_ip lidar_listen connect tags cpus port router_port < <(board_config "$name")
    echo "== $name ($ip)"
    # GOS runs its Host from the checkout itself; a board gets a copy of the staging copy
    local home="$dest"
    if [ "$ip" = local ]; then
        home="$src"
        on_board() { bash -c "$1"; }
    else
        on_board() { ssh "$ip" "$1"; }
        ssh "$ip" "printf '%s\n' $(printf '%q' "$sudo_pass") | sudo -S -p '' install -d -o \$USER -g \$USER $dest && mkdir -p ~/.local/bin ~/.local/share/uv/python"
        nice rsync -a "$HOME/.local/bin/uv" "$ip:.local/bin/uv"
        nice rsync -a "$HOME/.local/share/uv/python/" "$ip:.local/share/uv/python/"
        # AOS keeps its services' binaries through the sync, so they can restart until install.sh builds new ones
        local keep=()
        [ "$name" != aos ] || keep=(--exclude /packages/dimos-robots/crates/dimos-m20-controller/result --exclude /packages/dimos-hardware/crates/dimos-yesense-imu/result)
        nice rsync -a --delete --exclude /logs --exclude /.env ${keep[@]+"${keep[@]}"} "$dest/" "$ip:$dest/"
    fi
    # ssh joins its arguments unquoted, and the sudo password is a quote.
    on_board "bash -s -- $(printf '%q ' "$name" "$lan_ip" "$lidar_listen" "$connect" "$tags" "$cpus" "$port" "${router_port:-}" "$home" "$sudo_pass")" <<'REMOTE'
set -euo pipefail
name="$1" lan_ip="$2" lidar_listen="$3" connect="$4" tags="$5" cpus="$6" port="$7" router_port="$8" dest="$9" sudo_pass="${10}"
as_root() { echo "$sudo_pass" | sudo -S -p '' "$@"; }
cd "$dest"
# Settings in the unit's environment (beats any .env); gossip off, or NOS would hand AOS GOS's locator over its USB link.
[ "$connect" != - ] || connect=

# Loopback (the Host's own fragments), the robot LAN when the board listens there, and the lidar network.
listen_endpoints() {
    local endpoints="tcp/127.0.0.1:$1"
    [ "$lan_ip" = - ] || endpoints="$endpoints,tcp/$lan_ip:$1"
    [ "$lidar_listen" = - ] || endpoints="$endpoints,$lidar_listen"
    echo "$endpoints"
}

write_unit() {
    local unit="$1" port="$2" conflicts="$3" role="$4" tmp
    tmp=$(mktemp)
    cat > "$tmp" <<UNIT
[Unit]
Description=DimOS Host $name on :$port ($role): zenoh router + fragment supervisor
After=network-online.target
Wants=network-online.target
${conflicts:+Conflicts=$conflicts}

[Service]
User=$USER
WorkingDirectory=$dest
ExecStart=$dest/.venv/bin/dimos host start --foreground
Environment=PATH=$dest/.venv/bin:/usr/local/bin:/usr/bin:/bin
# Loopback first: the Host's own fragments dial it.
Environment=HOST__LISTEN=$(listen_endpoints "$port")
Environment=HOST__NAME=$name HOST__TAGS=$tags HOST__CONNECT=$connect HOST__AUTODISCOVERY=false HOST__GOSSIP=false
# Off the vendor's real-time cores (isolcpus); fragments inherit both.
CPUAffinity=$cpus
Nice=10
# The memlock a fragment's system check asks for (it cannot sudo prlimit itself).
LimitMEMLOCK=67108864
# CAP_NET_RAW for the M20 controller's motor bus (AF_PACKET), CAP_SYS_NICE for its SCHED_FIFO pinning; fragments inherit both.
AmbientCapabilities=CAP_NET_RAW CAP_SYS_NICE
LimitRTPRIO=99
# The serial ports' group (dialout) for YesenseImu on /dev/ttyS9, and video for the Rockchip encoder/cameras
SupplementaryGroups=dialout video
Restart=always
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=45

[Install]
WantedBy=multi-user.target
UNIT
    as_root install -m 644 "$tmp" "/etc/systemd/system/$unit"
    rm -f "$tmp"
}

# NOS: with the drdds bridge running it owns :7447 and the Host sits on :7448; without it the Host is the robot's :7447 router
if [ -z "$router_port" ]; then
    write_unit dimos-host.service "$port" "" "the board's Host"
    wanted=dimos-host.service
else
    write_unit dimos-host.service "$port" dimos-host-router.service "vendor mode, beside the drdds bridge"
    write_unit dimos-host-router.service "$router_port" dimos-host.service "rust mode, the robot's router"
    wanted=dimos-host.service other=dimos-host-router.service
    if ! systemctl is-active -q drdds-zenoh-bridge.service; then
        wanted=dimos-host-router.service other=dimos-host.service
    fi
    as_root systemctl disable "$other" >/dev/null 2>&1
fi
as_root systemctl daemon-reload
as_root systemctl enable "$wanted" >/dev/null 2>&1
# AOS: the M20 controller and its body IMU as services in rl_deploy's and yesense_node's place, so a run stopping leaves the robot held and charging; off in vendor mode
m20_services=
if [ "$name" = aos ]; then
    if systemctl is-active -q rl_deploy.service; then
        as_root systemctl disable --now m20-controller.service m20-imu.service >/dev/null 2>&1 || true
    else
        # built while the old services hold the robot (a failed build leaves them running), with the last install's settings
        as_root bash packages/dimos-robots/crates/dimos-m20-controller/service/install.sh
        # the controller lies a standing robot down and stops before the router restarts under it, not on a stale IMU
        as_root systemctl stop m20-controller.service m20-imu.service >/dev/null 2>&1 || true
        m20_services=1
    fi
fi
# A Host reads its revision once at start, so a re-sync restarts it.
as_root systemctl restart "$wanted"
echo "$wanted: $(systemctl is-active "$wanted")"
if [ -n "$m20_services" ]; then
    as_root systemctl enable m20-imu.service m20-controller.service >/dev/null 2>&1
    as_root systemctl start m20-imu.service m20-controller.service
    echo "m20-imu.service: $(systemctl is-active m20-imu.service), m20-controller.service: $(systemctl is-active m20-controller.service)"
fi
REMOTE
}

stage
for board in "${boards[@]}"; do
    install_board "$board"
done
