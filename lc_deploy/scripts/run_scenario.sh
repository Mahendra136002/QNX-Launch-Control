#!/bin/sh
# run_scenario.sh - replay a fault scenario with the fault injector.
# Usage:  sh /tmp/run_scenario.sh overheat_hold      (looks for /tmp/overheat_hold.scn)
BIN=${BIN:-/tmp}
name=${1%.scn}
if [ -z "$name" ]; then
    echo "usage: $0 <scenario>     available:"
    ls "$BIN"/*.scn 2>/dev/null | sed 's#.*/##; s#\.scn##; s#^#    #'
    exit 1
fi
exec "$BIN/lc_fault_injector" "$BIN/$name.scn"
