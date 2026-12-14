#!/usr/bin/env bash
#
# The VirtualBox VMs of the AppImage tests: a stock Ubuntu Desktop 26.04 and disposable
# clones of it. See ../README.md.
#
#   ./vm.sh build                        install the base VM and snapshot it as "golden" (once, about 30 minutes)
#   ./vm.sh new <name>                   linked clone of the golden snapshot, started headless, waits for SSH
#   ./vm.sh login <name>                 log in at the GDM screen (Wayland session) and turn off the idle lock
#   ./vm.sh ssh <name> [cmd...]          SSH into the clone, or run a command there
#   ./vm.sh gui <name> <cmd...>          run a command inside the clone's desktop session (needs login first)
#   ./vm.sh copy <name> <src...> <dest>  copy host files and folders to <dest> in the clone, relative to its home folder
#   ./vm.sh shot <name> [file]           screenshot of the clone's screen (PNG), prints the path
#   ./vm.sh keys <name> <hex...>         raw scancodes: Enter "1c 9c", Esc "01 81", Ctrl+C "1d 2e ae 9d"
#   ./vm.sh mouse <name> <args>          mouse input in screenshot pixels, see mouse.py (click X Y, drag, scroll)
#   ./vm.sh stop <name>                  clean shutdown
#   ./vm.sh start <name>                 start a stopped clone, waits for SSH
#   ./vm.sh rm <name>                    power off and delete the clone
#   ./vm.sh list                         clones with state and SSH port
#
# <name> "base" means the base VM itself. Clones never change it.
#
# The ISO, the SSH key and the screenshots are kept in ./cache, which Git ignores. The VMs
# are in VirtualBox's default machine folder.

set -euo pipefail

export VBOX_RELEASE_LOG_DEST=nofile
# ssh forwards the host's locale and the guest only has en_US.
export LC_ALL=C.UTF-8 LANG=C.UTF-8

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
readonly DIR
readonly CACHE="$DIR/cache"
readonly MIRROR="https://releases.ubuntu.com/26.04"
readonly BASE="dimos-appimage-base"
readonly SNAPSHOT="golden"
readonly PREFIX="dimos-appimage-"
readonly KEY="$CACHE/ssh/id_ed25519"
readonly VM_USER="tester"
readonly VM_PASS="tester"
readonly MEMORY_MB=16384
readonly CPUS=8
readonly DISK_MB=102400  # grows as it is used
# VirtualBox 7.2.20 forwards nothing for a rule added to a running VM with the guest address left empty.
readonly GUEST_IP="10.0.2.15"
readonly FIRST_PORT=2230

SSH_OPTS=(-i "$KEY" -o IdentitiesOnly=yes -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null
          -o LogLevel=ERROR -o ConnectTimeout=5 -o ServerAliveInterval=30)

die() { echo "vm.sh: $*" >&2; exit 1; }

vm_name() { if [[ "$1" == base ]]; then echo "$BASE"; else echo "$PREFIX$1"; fi; }
vm_exists() { VBoxManage showvminfo "$1" >/dev/null 2>&1; }
vm_info() { VBoxManage showvminfo "$1" --machinereadable; }
vm_state() { vm_info "$1" | sed -n 's/^VMState="\(.*\)"/\1/p'; }
vm_port() { vm_info "$1" | sed -n 's/^Forwarding([0-9]*)="ssh,tcp,[^,]*,\([0-9]*\),.*/\1/p'; }

used_ports() {
  local vm
  VBoxManage list vms | sed -n 's/^"\(.*\)" {.*/\1/p' | while read -r vm; do vm_port "$vm"; done
}

free_port() {
  local port=$FIRST_PORT used listening
  used="$(used_ports)"
  listening="$(ss -ltn)"
  while grep -qx "$port" <<<"$used" || grep -q ":$port " <<<"$listening"; do port=$((port + 1)); done
  echo "$port"
}

ssh_vm() {  # $1 = vm, rest = command
  local vm="$1" port
  shift
  port="$(vm_port "$vm")"
  [[ -n "$port" ]] || die "no ssh port forward on '$vm'"
  ssh "${SSH_OPTS[@]}" -p "$port" "$VM_USER@127.0.0.1" "$@"
}

wait_ssh() {  # $1 = vm, $2 = timeout in seconds
  local deadline=$((SECONDS + $2))
  while ((SECONDS < deadline)); do
    ssh_vm "$1" true 2>/dev/null && return 0
    sleep 3
  done
  die "'$1' did not answer over SSH in $2 s"
}

wait_off() {  # $1 = vm, $2 = timeout in seconds
  local deadline=$((SECONDS + $2))
  while ((SECONDS < deadline)); do
    [[ "$(vm_state "$1")" == poweroff ]] && return 0
    sleep 2
  done
  return 1
}

# The GDM greeter is a Wayland session too, so only count the user's own sessions.
# The output is captured first: grep -q on a pipe exits early and pipefail then reports failure.
has_wayland_session() {
  local types
  types="$(ssh_vm "$1" 'for s in $(loginctl list-sessions --no-legend | awk "\$3 == \"'"$VM_USER"'\" {print \$1}"); do loginctl show-session "$s" -p Type --value; done')"
  grep -qx wayland <<<"$types"
}

wait_wayland_session() {  # $1 = vm, $2 = timeout in seconds
  local deadline=$((SECONDS + $2))
  while ((SECONDS < deadline)); do
    has_wayland_session "$1" && return 0
    sleep 2
  done
  return 1
}

# VirtualBox 7.2.20 on a host with kernel 7.0 does not wake a halted vCPU when its timer
# expires. The vCPU sleeps until an outside event arrives (a network packet, a key), so an
# idle VM freezes for up to 40 s at a time and VBox.log fills with "TM: Giving up catch-up
# attempt". With one idle-priority spinner pinned to every vCPU no vCPU ever halts.
# Cost: every running VM keeps 8 host threads busy, and the guest's load average and total
# CPU use read as fully busy. Real work preempts SCHED_IDLE at once. Nothing is written to
# the VM's disk.
keep_awake() {
  ssh_vm "$1" 'for c in $(seq 0 $(($(nproc) - 1))); do
                 sudo -n systemd-run --quiet --unit keep-awake-$c --collect chrt -i 0 taskset -c $c sh -c "while :; do :; done" || exit 1
               done' ||
    echo "vm.sh: could not start the keep-awake units on '$1', expect freezes" >&2
}

# The newest desktop ISO of the release, checked against Ubuntu's checksum list. Sets ISO.
fetch_iso() {
  local line name
  line="$(wget -q -O- "$MIRROR/SHA256SUMS" | grep 'desktop-amd64\.iso$' | sort -V -k 2 | tail -1)" || true
  [[ -n "$line" ]] || die "could not find the desktop ISO in $MIRROR/SHA256SUMS"
  name="${line##*\*}"
  ISO="$CACHE/iso/$name"
  mkdir -p "$CACHE/iso"
  if [[ ! -f "$ISO" ]]; then
    wget --continue -O "$ISO.part" "$MIRROR/$name" || die "download of $name failed, run build again to continue it"
    mv "$ISO.part" "$ISO"
  fi
  (cd "$CACHE/iso" && sha256sum --check --quiet <<<"$line") || die "delete $ISO and build again"
}

# VirtualBox's own answers file takes the host's locale, installs the smaller package
# selection and makes no swap file. This one installs what the installer's "extended
# selection" with default answers gives, plus the SSH server and passwordless sudo.
write_autoinstall() {  # $1 = file
  cat > "$1" <<EOF
#cloud-config
autoinstall:
  version: 1
  locale: en_US.UTF-8
  timezone: Etc/UTC
  keyboard:
    layout: us
  source:
    id: ubuntu-desktop
  storage:
    layout:
      name: direct
    swap:
      size: 8G
  identity:
    hostname: dimos-vm
    username: $VM_USER
    realname: $VM_USER
    password: '@@VBOX_INSERT_USER_PASSWORD_SHACRYPT512@@'
  ssh:
    install-server: true
    authorized-keys:
      - $(cat "$KEY.pub")
  late-commands:
    # sudo-rs ignores files with a dot in the name.
    - echo '$VM_USER ALL=(ALL) NOPASSWD:ALL' > /target/etc/sudoers.d/90-nopasswd
    - chmod 440 /target/etc/sudoers.d/90-nopasswd
  shutdown: reboot
EOF
}

cmd_build() {
  local port disk
  ! vm_exists "$BASE" || die "the base VM exists. To build it again, delete every clone, then run: VBoxManage unregistervm $BASE --delete"
  /usr/bin/python3 -c 'import vboxapi' 2>/dev/null ||
    die "/usr/bin/python3 cannot import vboxapi. The mouse command needs VirtualBox's Python bindings"
  fetch_iso
  if [[ ! -f "$KEY" ]]; then
    mkdir -p "$CACHE/ssh"
    ssh-keygen -q -t ed25519 -N '' -C dimos-appimage-vm -f "$KEY"
  fi
  write_autoinstall "$CACHE/autoinstall.yaml"

  port="$(free_port)"
  VBoxManage createvm --name "$BASE" --ostype Ubuntu_64 --register >/dev/null
  disk="$(dirname "$(vm_info "$BASE" | sed -n 's/^CfgFile="\(.*\)"/\1/p')")/$BASE.vdi"
  # The USB tablet takes absolute mouse positions, which mouse.py sends.
  VBoxManage modifyvm "$BASE" --memory "$MEMORY_MB" --cpus "$CPUS" --firmware efi --ioapic on --rtcuseutc on \
    --graphicscontroller vmsvga --vram 128 --usb-ohci on --mouse usbtablet \
    --audio-driver default --audio-controller ac97 --audio-codec ad1980 --audio-enabled on --audio-out on --audio-in on \
    --nic1 nat --natpf1 "ssh,tcp,127.0.0.1,$port,$GUEST_IP,22"
  VBoxManage createmedium disk --filename "$disk" --size "$DISK_MB" >/dev/null
  # With the host cache two busy clones on a spinning disk do not stall each other. The
  # clones are disposable, so cached writes are fine.
  VBoxManage storagectl "$BASE" --name SATA --add sata --controller IntelAhci --portcount 1 --hostiocache on
  VBoxManage storageattach "$BASE" --storagectl SATA --port 0 --device 0 --type hdd --medium "$disk"
  VBoxManage storagectl "$BASE" --name IDE --add ide
  # VirtualBox writes its installer files next to the answers file and not into the VM's
  # folder, where they would stay behind when the VM is deleted.
  VBoxManage unattended install "$BASE" --iso="$ISO" --script-template="$CACHE/autoinstall.yaml" \
    --auxiliary-base-path="$CACHE/unattended-" --user="$VM_USER" --user-password="$VM_PASS" \
    --no-install-additions --start-vm=headless >/dev/null

  echo "Installing Ubuntu. This takes about 15 minutes. To watch: $0 shot base"
  wait_ssh "$BASE" 3600
  keep_awake "$BASE"
  echo "Installing the updates."
  # The first login then starts the desktop and not the welcome wizard.
  ssh_vm "$BASE" 'set -e
                  mkdir -p ~/.config
                  echo yes > ~/.config/gnome-initial-setup-done
                  sudo apt-get -o DPkg::Lock::Timeout=600 update
                  sudo env DEBIAN_FRONTEND=noninteractive apt-get -o DPkg::Lock::Timeout=600 -y full-upgrade
                  sudo snap wait system seed.loaded
                  sudo snap refresh'
  # A first login, so that a clone does not spend its own first login on one-time setup.
  cmd_stop base
  cmd_start base
  cmd_login base
  sleep 60
  cmd_stop base
  VBoxManage snapshot "$BASE" take "$SNAPSHOT" \
    --description "Ubuntu Desktop from $(basename "$ISO") with all updates of $(date +%F). Added: SSH server and key, passwordless sudo." >/dev/null
  echo "$BASE is built"
}

cmd_new() {
  local vm port
  [[ "$1" != base ]] || die "'base' is not a clone"
  vm_exists "$BASE" || die "there is no base VM yet. Run '$0 build' first, it takes about 30 minutes"
  [[ -f "$KEY" ]] || die "the SSH key of the base VM is not in $CACHE/ssh. Copy that folder from the checkout that built the VM"
  vm="$(vm_name "$1")"
  port="$(free_port)"
  VBoxManage clonevm "$BASE" --snapshot "$SNAPSHOT" --options link --name "$vm" --register >/dev/null
  VBoxManage modifyvm "$vm" --natpf1 delete ssh
  VBoxManage modifyvm "$vm" --natpf1 "ssh,tcp,127.0.0.1,$port,$GUEST_IP,22"
  cmd_start "$1"
  echo "$vm is up, SSH port $port"
}

# SSH answers about 10 s before the login screen can take keys. The greeter's
# session exists that whole time, so go by how long its gnome-shell has run.
wait_greeter() {  # $1 = vm, $2 = timeout in seconds
  local deadline=$((SECONDS + $2)) age
  while ((SECONDS < deadline)); do
    age="$(ssh_vm "$1" 'ps -u gdm-greeter -o etimes=,comm= | awk "\$2 == \"gnome-shell\" {print \$1; exit}"')"
    [[ -n "$age" && "$age" -ge 12 ]] && return 0
    sleep 2
  done
  return 1
}

cmd_login() {
  local vm
  vm="$(vm_name "$1")"
  has_wayland_session "$vm" || wait_greeter "$vm" 120 || die "no login screen on '$vm', look at: $0 shot $1"
  for _ in 1 2 3; do
    has_wayland_session "$vm" && break
    # Enter picks the user on the GDM screen, then the password field has focus.
    VBoxManage controlvm "$vm" keyboardputscancode 1c 9c
    sleep 3
    VBoxManage controlvm "$vm" keyboardputstring "$VM_PASS"
    VBoxManage controlvm "$vm" keyboardputscancode 1c 9c
    wait_wayland_session "$vm" 30 && break
  done
  has_wayland_session "$vm" || die "no Wayland session on '$vm', look at: $0 shot $1"
  # No idle blank or lock, so screenshots keep showing the desktop.
  ssh_vm "$vm" 'gsettings set org.gnome.desktop.session idle-delay 0 &&
                gsettings set org.gnome.desktop.screensaver lock-enabled false'
  echo "$vm has a Wayland session"
}

cmd_gui() {
  local vm cmd
  vm="$(vm_name "$1")"
  shift
  printf -v cmd '%q ' "$@"
  # XWayland's auth file has a random suffix.
  ssh_vm "$vm" "export XDG_RUNTIME_DIR=/run/user/\$(id -u) WAYLAND_DISPLAY=wayland-0 DISPLAY=:0
                export XAUTHORITY=\$(ls \$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.* 2>/dev/null | head -1)
                $cmd"
}

cmd_copy() {
  local vm
  vm="$(vm_name "$1")"
  shift
  scp "${SSH_OPTS[@]}" -P "$(vm_port "$vm")" -r "${@:1:$#-1}" "$VM_USER@127.0.0.1:${!#}"
}

cmd_shot() {
  local vm file
  vm="$(vm_name "$1")"
  file="${2:-$CACHE/shots/$1-$(date +%H%M%S).png}"
  mkdir -p "$(dirname "$file")"
  VBoxManage controlvm "$vm" screenshotpng "$file"
  echo "$file"
}

cmd_stop() {
  local vm
  vm="$(vm_name "$1")"
  [[ "$(vm_state "$vm")" == running ]] || return 0
  ssh_vm "$vm" 'sudo poweroff' 2>/dev/null || true
  wait_off "$vm" 90 || { VBoxManage controlvm "$vm" poweroff; wait_off "$vm" 30; }
}

cmd_start() {
  local vm
  vm="$(vm_name "$1")"
  VBoxManage startvm "$vm" --type headless >/dev/null
  wait_ssh "$vm" 180
  keep_awake "$vm"
}

cmd_rm() {
  local vm
  vm="$(vm_name "$1")"
  [[ "$1" != base ]] || die "refusing to delete the base VM"
  if [[ "$(vm_state "$vm")" == running ]]; then
    VBoxManage controlvm "$vm" poweroff >/dev/null 2>&1
    wait_off "$vm" 30 || true
  fi
  VBoxManage unregistervm "$vm" --delete >/dev/null 2>&1
}

cmd_list() {
  local vm
  VBoxManage list vms | sed -n "s/^\"$PREFIX\(.*\)\" {.*/\1/p" | { grep -vx base || true; } | while read -r vm; do
    printf '%-24s %-10s ssh port %s\n' "$vm" "$(vm_state "$PREFIX$vm")" "$(vm_port "$PREFIX$vm")"
  done
}

command="${1:-}"
[[ $# -gt 0 ]] && shift
case "$command" in
  build | list) "cmd_$command" ;;
  new | login | shot | stop | start | rm) [[ $# -ge 1 ]] || die "usage: $0 $command <name>"; "cmd_$command" "$@" ;;
  ssh) [[ $# -ge 1 ]] || die "usage: $0 ssh <name> [cmd...]"; vm="$(vm_name "$1")"; shift; ssh_vm "$vm" "$@" ;;
  gui) [[ $# -ge 2 ]] || die "usage: $0 gui <name> <cmd...>"; cmd_gui "$@" ;;
  copy) [[ $# -ge 3 ]] || die "usage: $0 copy <name> <src...> <dest>"; cmd_copy "$@" ;;
  keys) [[ $# -ge 2 ]] || die "usage: $0 keys <name> <hex...>"; vm="$(vm_name "$1")"; shift; VBoxManage controlvm "$vm" keyboardputscancode "$@" ;;
  # vboxapi is installed for the system Python only.
  mouse) [[ $# -ge 2 ]] || die "usage: $0 mouse <name> <args>"; vm="$(vm_name "$1")"; shift; /usr/bin/python3 "$DIR/mouse.py" "$vm" "$@" ;;
  *) sed -n '3,23p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
