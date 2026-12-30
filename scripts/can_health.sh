#!/usr/bin/env bash
# Read-only. A motor watchdog trip can occur with zero adapter errors.
set -uo pipefail
case ${1:-} in
    --local) ;;
    "") exec env -u LD_LIBRARY_PATH ssh -T -o BatchMode=yes -o ConnectTimeout=6 -- \
        "${YAM_ARM_HOST:-linearbot}" bash -s -- --local < "$0" ;;
    *) echo "Usage: $0 [--local]" >&2; exit 2 ;;
esac

echo "CAN host: $(hostname)"
if command -v vcgencmd >/dev/null; then vcgencmd get_throttled; fi
status=0

interfaces=(can_left can_right)
if [[ -d /sys/class/net/can_base ]]; then interfaces+=(can_base); fi
for i in "${interfaces[@]}"; do
    echo "════════════════════ $i ════════════════════"
    if ! ip link show "$i" &>/dev/null; then
        echo "  NOT PRESENT (adapter unplugged or arm unpowered)"
        status=1
        continue
    fi
    ip -details -statistics link show "$i" | sed 's/^/  /' || status=1
    echo
done

echo "════════════════════ USB link ════════════════════"
lsusb | grep -i "1d50:606f" || echo "  no gs_usb/canable2 adapters enumerated"
echo
for d in /sys/bus/usb/devices/*; do
    [ -f "$d/product" ] || continue
    if grep -qi "canable\|gs_usb" "$d/product" 2>/dev/null; then
        echo "  $(basename "$d"): $(cat "$d/product") @ $(cat "$d/speed")Mbps"
    fi
done

echo
echo "════════════════════ kernel log ════════════════════"
(dmesg 2>/dev/null || sudo -n dmesg 2>/dev/null) | grep -iE "can[0-9_]|gs_usb|bus-off|over-current|USB disconnect|under.?voltage|voltage normalised" | tail -15 \
    || echo "  (no matching kernel messages available)"

cat <<'EOF'

──────────────────────── what to check on the wire ────────────────────────
Termination is the single most common cause of flaky CAN. The bus needs
exactly 120 ohm at EACH END and nothing in between — two resistors total.

  With everything POWERED OFF, measure across CANH/CANL:
      ~60 ohm  -> correct (two 120s in parallel)
      ~120 ohm -> only one terminator; the far end is missing
      <50 ohm  -> too many terminators (a motor with its jumper still set)
      open     -> no termination / broken conductor

Also: keep stubs off the daisy-chain under ~30 cm, reseat every connector
(especially the arm that errors more), and verify both adapters run the
same bitrate as the motors (`bitrate` field above).

Zero counters alone cannot rule out a missed motor deadline.
EOF
exit "$status"
