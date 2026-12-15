#!/bin/sh
# stop_all.sh - stop every launch-control process and remove the shared state.
for p in lc_flight_director lc_gnc lc_staging lc_propulsion lc_crew_mon \
         lc_window_mon lc_gnd_mon lc_range_mon lc_prop_mon lc_wx_mon \
         lc_telemetry_rm lc_sensor_sim lc_health_mon lc_ground_control lc_fault_injector; do
    slay -f "$p" > /dev/null 2>&1 && echo "  stopped $p"
done
rm -f /dev/shmem/lc_state
echo "All stopped, shared state removed."
