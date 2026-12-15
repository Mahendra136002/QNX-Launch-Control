#!/bin/sh
# status.sh - show what is running, its priority and thread state.
echo "=== registered servers (/dev/name/local) ==="
ls /dev/name/local 2>/dev/null | grep lc_
echo ""
echo "=== resource manager paths (/dev/rocket) ==="
ls /dev/rocket 2>/dev/null
echo ""
echo "=== processes: priority and state (RECEIVE = idle, waiting for work) ==="
pidin 2>/dev/null | grep -E "lc_|pid"
