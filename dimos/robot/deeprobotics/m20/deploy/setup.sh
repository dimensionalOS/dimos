#!/usr/bin/env bash
# Copyright 2026 Dimensional Inc.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

deploy_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bridge_dir="$deploy_dir/../onboard/drdds-zenoh-bridge/cpp"
navigation_host="${M20_NAVIGATION_HOST:-user@10.21.31.106}"

if ! systemctl cat rsdriver.service >/dev/null 2>&1; then
  echo "Run this from the DimOS checkout on GOS (10.21.31.104)." >&2
  exit 1
fi

# Checked before anything changes on either board, so a failure leaves the robot as it was.
echo "Checking NOS (${navigation_host})..."
ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=10 "$navigation_host" '
  set -eu
  # the install runs over ssh with the files on stdin, so it has no way to ask for a password
  if ! sudo -n true 2>/dev/null; then
    echo "sudo on NOS needs a password; give the user passwordless sudo there first" >&2
    exit 1
  fi
  # a dimos Host of the Rust stack listens on the port the bridge needs; a bridge already installed may hold it
  if sudo -n ss -ltnpH "sport = :7447" | grep -v m20_drdds_zenoh | grep -q .; then
    echo "Port 7447 on NOS is taken, so the bridge cannot listen: m20tool boot_mode vendor --now turns the dimos Hosts off" >&2
    exit 1
  fi
'

echo "Building the M20 DrDDS/Zenoh bridge on GOS..."
"$bridge_dir/build.sh"

stage_dir="$(mktemp -d /tmp/dimos-m20-deploy.XXXXXX)"
trap 'rm -r "$stage_dir"' EXIT
install -Dm755 "$bridge_dir/build/m20_drdds_zenoh_bridge" \
  "$stage_dir/m20_drdds_zenoh_bridge"
install -Dm644 "$deploy_dir/drdds-zenoh-bridge.service" \
  "$stage_dir/drdds-zenoh-bridge.service"
install -Dm644 "$deploy_dir/localization.service.d/10-dimos-lio.conf" \
  "$stage_dir/10-dimos-lio.conf"

echo "Masking the obsolete GOS lidar driver..."
sudo systemctl mask --now rsdriver.service
sudo systemctl disable --now dimos-m20-fastdds-permissions.path 2>/dev/null || true
sudo systemctl disable --now dimos-m20-fastdds-permissions.service 2>/dev/null || true
sudo rm -f \
  /etc/systemd/system/rsdriver.service.d/10-dimos-shm-permissions.conf \
  /usr/local/libexec/dimos-m20-rsdriver-shm-permissions \
  /etc/systemd/system/dimos-m20-fastdds-permissions.path \
  /etc/systemd/system/dimos-m20-fastdds-permissions.service
sudo systemctl daemon-reload
! systemctl is-active --quiet rsdriver.service
! systemctl is-enabled --quiet rsdriver.service

echo "Installing vendor LIO and the bridge on NOS (${navigation_host})..."
tar -C "$stage_dir" -cf - . | ssh \
  -o StrictHostKeyChecking=accept-new \
  -o ConnectTimeout=10 \
  "$navigation_host" '
    set -eu
    setup_dir=$(mktemp -d /tmp/dimos-m20-setup.XXXXXX)
    trap '\''rm -r "$setup_dir"'\'' EXIT
    tar -xf - -C "$setup_dir"

    sudo install -Dm755 "$setup_dir/m20_drdds_zenoh_bridge" \
      /usr/local/libexec/m20_drdds_zenoh_bridge
    sudo install -Dm644 "$setup_dir/drdds-zenoh-bridge.service" \
      /etc/systemd/system/drdds-zenoh-bridge.service
    sudo install -Dm644 "$setup_dir/10-dimos-lio.conf" \
      /etc/systemd/system/localization.service.d/10-dimos-lio.conf

    sudo rm -f \
      /etc/systemd/system/drdds-zenoh-bridge.service.d/connect.conf \
      /etc/systemd/system/localization.service.d/lio.conf \
      /etc/systemd/system/planner.service.d/10-dimos-command-ownership.conf \
      /etc/systemd/system/multicast-relay.service.d/10-dimos-network-readiness.conf \
      /usr/local/libexec/dimos-m20-multicast-relay-supervisor
    sudo systemctl daemon-reload

    sudo systemctl stop drdds-zenoh-bridge.service localization.service
    # again now: a dimos Host router restarts on its own and may have taken the port since the first check
    if [ -n "$(sudo -n ss -ltnH "sport = :7447")" ]; then
      echo "Port 7447 on NOS is taken, so the bridge cannot listen: m20tool boot_mode vendor --now turns the dimos Hosts off" >&2
      exit 1
    fi
    # Masked: they only feed the vendor planner we do not use, and otherwise run at real-time priority on the cores the LIO needs.
    for unit in multicast-relay hsLidar planner traversability_estimation global_planner; do
      if [ -z "$(systemctl list-unit-files --no-legend "$unit.service")" ]; then
        continue
      fi
      sudo systemctl mask --now "$unit.service"
      if systemctl is-active --quiet "$unit.service"; then
        echo "$unit.service is still running after the mask" >&2
        exit 1
      fi
      test "$(systemctl is-enabled "$unit.service")" = masked
    done

    sudo systemctl unmask rsdriver.service localization.service \
      drdds-zenoh-bridge.service
    sudo systemctl enable rsdriver.service localization.service \
      drdds-zenoh-bridge.service
    sudo systemctl restart rsdriver.service
    sudo systemctl restart localization.service
    sudo systemctl restart drdds-zenoh-bridge.service

    systemctl is-active --quiet rsdriver.service
    systemctl is-active --quiet localization.service
    systemctl is-active --quiet drdds-zenoh-bridge.service
    # a bridge that failed to open zenoh still shows active for a moment, so wait for it to own the port
    for _attempt in $(seq 50); do
      sudo -n ss -ltnpH "sport = :7447" | grep -q m20_drdds_zenoh && break
      sleep 0.1
    done
    if ! sudo -n ss -ltnpH "sport = :7447" | grep -q m20_drdds_zenoh; then
      echo "the bridge is not listening on port 7447" >&2
      exit 1
    fi
    systemctl is-enabled --quiet rsdriver.service
    systemctl is-enabled --quiet localization.service
    systemctl is-enabled --quiet drdds-zenoh-bridge.service
    test -e /run/dimos-m20-lio-ready
  '

echo "M20 setup complete."
