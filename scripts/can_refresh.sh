#!/usr/bin/env bash
# Cycle only the arm CAN interfaces, never the base. Run after shutdown.
set -euo pipefail
case ${1:-} in
    --local) ;;
    "") exec env -u LD_LIBRARY_PATH ssh -T -o BatchMode=yes -o ConnectTimeout=6 -- \
        "${YAM_ARM_HOST:-i2rt@10.195.64.109}" bash -s -- --local < "$0" ;;
    *) echo "Usage: $0 [--local]" >&2; exit 2 ;;
esac

if [[ -d /home/i2rt/linearbot-arms ]]; then
    exec 9>>/home/i2rt/linearbot-arms/arms.lock
    flock -n 9 || { echo "Arm session active. Refusing CAN refresh." >&2; exit 1; }
fi
if pgrep -f 'sparklab_yam[./]driver|sparklab_yam/lib/sparklab_yam/driver|yam_driver' >/dev/null; then
    echo "Stop the arm drivers before refreshing CAN." >&2
    exit 1
fi
for device in can_left can_right; do
    ip link show dev "$device" >/dev/null
done
for device in can_left can_right; do
    sudo -n ip link set dev "$device" down
    sudo -n ip link set dev "$device" type can bitrate 1000000
    sudo -n ip link set dev "$device" up
    ip -br link show dev "$device"
done
