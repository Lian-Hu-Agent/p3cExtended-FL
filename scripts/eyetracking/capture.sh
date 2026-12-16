#!/bin/bash
# Capture USB traffic for the eye tracker's bus with usbmon.
# Usage: capture.sh <label> [seconds=30] [bus]   -> captures/<label>.pcap
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/../lib.sh"
label=${1:?label}; secs=${2:-30}
case $label in
    ''|.*|*[!A-Za-z0-9._-]*) echo "invalid label: use letters, digits, '.', '_' or '-' (no leading dot)" >&2; exit 2 ;;
esac
case $secs in
    ''|*[!0-9]*) echo "seconds must be a positive integer" >&2; exit 2 ;;
esac
[ "$secs" -gt 0 ] || { echo "seconds must be a positive integer" >&2; exit 2; }
detect_bus() {
    local d
    for d in /sys/bus/usb/devices/*; do
        [ -f "$d/idVendor" ] && [ -f "$d/idProduct" ] && [ -f "$d/busnum" ] || continue
        if [ "$(cat "$d/idVendor")" = "2104" ] && [ "$(cat "$d/idProduct")" = "0220" ]; then
            cat "$d/busnum"; return 0
        fi
    done
    echo 1
}
bus=${3:-${USBMON_BUS:-$(detect_bus)}}
case $bus in
    ''|*[!0-9]*) echo "invalid usbmon bus: $bus" >&2; exit 2 ;;
esac
command -v tcpdump >/dev/null 2>&1 || { echo "tcpdump is not installed" >&2; exit 1; }
umask 077
dir=$PIMAX_REPO/captures
mkdir -p "$dir"
chmod 700 "$dir" 2>/dev/null || true
out="$dir/$label.pcap"
log="$dir/.$label.pcap.log"
rm -f "$out" "$log"
set +e
timeout "$secs" tcpdump -i "usbmon$bus" -s 0 -U -w "$out" 2>"$log"
rc=$?
set -e
tail -1 "$log" 2>/dev/null || true
rm -f "$log"
if [ "$rc" -ne 0 ] && [ "$rc" -ne 124 ]; then
    rm -f "$out"
    echo "tcpdump on usbmon$bus failed (exit $rc)" >&2
    exit "$rc"
fi
[ -s "$out" ] || { echo "capture produced no data" >&2; exit 1; }
echo "wrote $out (bus $bus)"
