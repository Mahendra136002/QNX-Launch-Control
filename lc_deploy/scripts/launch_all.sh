#!/bin/sh
# launch_all.sh - start the whole launch-control system on the QNX target.
#
# Usage (as root, on the target):
#     sh /tmp/launch_all.sh                 binaries and limits.cfg in /tmp
#     sh /tmp/launch_all.sh /data/lc        binaries and limits.cfg in /data/lc
#
# Starts every server bottom-up with its planned priority (on -p) and waits
# until each one has registered its name before starting the next, so every
# server exists before its clients connect. Output goes to /tmp/<name>.log.

BIN=${1:-/tmp}
CFG=$BIN/limits.cfg
cd "$BIN" || exit 1

if [ ! -f "$CFG" ]; then
    echo "WARNING: $CFG not found - programs will use built-in defaults"
fi

# fresh shared memory (it is recreated by the first process)
rm -f /dev/shmem/lc_state

start() {   # start <priority> <program> <path that appears when it is ready>
    prio=$1; prog=$2; ready=$3
    if [ ! -x "./$prog" ]; then
        echo "  MISSING: $BIN/$prog  (upload it first)"
        return
    fi
    on -p "$prio" "./$prog" "$CFG" > "/tmp/$prog.log" 2>&1 &
    if waitfor "$ready" 5 > /dev/null 2>&1; then
        echo "  started $prog  (priority $prio)"
    else
        echo "  $prog did not come up - see /tmp/$prog.log"
    fi
}

echo "Starting launch control from $BIN"
start 40 lc_health_mon      /dev/name/local/lc_health_mon
start 50 lc_sensor_sim      /dev/name/local/lc_sensor_sim
start 10 lc_telemetry_rm    /dev/rocket/telemetry
start 30 lc_wx_mon          /dev/name/local/lc_wx_mon
start 50 lc_prop_mon        /dev/name/local/lc_prop_mon
start 60 lc_range_mon       /dev/name/local/lc_range_mon
start 35 lc_gnd_mon         /dev/name/local/lc_gnd_mon
start 45 lc_window_mon      /dev/name/local/lc_window_mon
start 55 lc_crew_mon        /dev/name/local/lc_crew_mon
start 50 lc_propulsion      /dev/name/local/lc_propulsion
start 48 lc_staging         /dev/name/local/lc_staging
start 55 lc_gnc             /dev/name/local/lc_gnc
start 45 lc_flight_director /dev/name/local/lc_flight_director

echo ""
echo "All started. Logs: /tmp/lc_*.log"
echo "Now open the console:      $BIN/lc_ground_control"
echo "Fault injector:            $BIN/lc_fault_injector"
echo "Live director output:      tail -f /tmp/lc_flight_director.log"
