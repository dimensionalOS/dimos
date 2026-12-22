#!/bin/sh
# Cuts or restores the network of the test machine. Run it inside the VM.
#
#   network.sh off   only loopback and the VirtualBox NAT host (the SSH session) stay reachable
#   network.sh on    normal network
#
# The rules do not survive a reboot.

set -eu

case "${1:-}" in
  off)
    sudo nft list table inet ait_offline > /dev/null 2>&1 && exit 0
    sudo nft -f - <<'RULES'
table inet ait_offline {
  chain output {
    type filter hook output priority 0; policy drop;
    oifname "lo" accept
    ip daddr 10.0.2.2 accept
  }
}
RULES
    ;;
  on)
    sudo nft delete table inet ait_offline 2> /dev/null || true
    ;;
  *)
    echo "usage: network.sh on|off" >&2
    exit 2
    ;;
esac
