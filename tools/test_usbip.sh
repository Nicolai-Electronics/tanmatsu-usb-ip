#!/usr/bin/env bash
# PC-side test script for the tanmatsu USB/IP server.
#
# Run this on a Linux PC that can reach the board's WiFi IP (shown on the
# board's display). Requires the usbip tools:
#   Debian/Ubuntu: sudo apt install linux-tools-common linux-tools-$(uname -r)
#   Fedora:        sudo dnf install kernel-tools (usbip)
#
# Usage:
#   ./tools/test_usbip.sh <board-ip>             list, attach, show new device
#   ./tools/test_usbip.sh <board-ip> --detach    ... then detach again
#   ./tools/test_usbip.sh <board-ip> --watch     ... then poll; Ctrl-C detaches
#
# The board must have a device plugged into its USB-A port; the server
# advertises it as busid "1-1" on TCP port 3240.
set -u

BOARD_IP="${1:-${BOARD_IP:-}}"
MODE="${2:-attach}"

if [ -z "$BOARD_IP" ]; then
    echo "usage: $0 <board-ip> [--detach|--watch]" >&2
    exit 2
fi
if ! command -v usbip >/dev/null 2>&1; then
    echo "error: 'usbip' command not found. Install it first, e.g.:" >&2
    echo "  sudo apt install linux-tools-common linux-tools-\$(uname -r)" >&2
    exit 1
fi

BEFORE=/tmp/tanmatsu_lsusb_before.txt
AFTER=/tmp/tanmatsu_lsusb_after.txt

do_detach() {
    local port
    port=$(usbip port 2>/dev/null | sed -n 's/^Port \([0-9]*\):.*/\1/p' | head -n1)
    if [ -n "$port" ]; then
        echo "== Detaching port $port =="
        usbip detach -p "$port"
    else
        echo "(nothing attached according to 'usbip port')"
    fi
}

echo "== Step 1: list remote devices on $BOARD_IP =="
if ! LIST=$(usbip list -r "$BOARD_IP" 2>&1); then
    echo "$LIST"
    echo
    echo "usbip list failed: is the USB/IP server running (tcp/3240) and reachable?" >&2
    exit 1
fi
echo "$LIST"
echo

# Extract the first busid (lines like "        1-1: Product Name").
BUSID=$(printf '%s\n' "$LIST" | sed -n 's/^[[:space:]]*\([0-9][0-9.-]*\):.*/\1/p' | head -n1)
if [ -z "$BUSID" ]; then
    echo "No exportable device found." >&2
    echo "Plug a USB device into the board's USB-A port and retry." >&2
    exit 1
fi

echo "== Step 2: attach busid $BUSID =="
lsusb > "$BEFORE" 2>/dev/null
if ! usbip attach -r "$BOARD_IP" -b "$BUSID"; then
    echo "usbip attach failed." >&2
    exit 1
fi
echo "attached OK"
echo

sleep 1
lsusb > "$AFTER" 2>/dev/null
echo "== Step 3: new local USB device (lsusb diff) =="
if diff "$BEFORE" "$AFTER" 2>/dev/null | grep -q '^>'; then
    diff "$BEFORE" "$AFTER" | grep '^>'
else
    echo "(no new device appeared in lsusb - check 'dmesg | tail' on this PC)"
fi
echo

case "$MODE" in
    --detach)
        do_detach
        ;;
    --watch)
        echo "== Watch mode: refreshing 'usbip port' every 5 s; Ctrl-C detaches and exits =="
        trap 'echo; do_detach; exit 0' INT
        while true; do
            usbip port
            sleep 5
        done
        ;;
    *)
        echo "== Done. Detach again with: usbip detach -p \$(usbip port | sed -n 's/^Port \\([0-9]*\\):.*/\\1/p' | head -n1) =="
        echo "   or rerun this script with --detach"
        ;;
esac