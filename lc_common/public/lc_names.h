/*
 * lc_names.h - Registered server names, process IDs and priorities.
 *
 * Servers register these names with name_attach(); clients find them
 * with name_open(). They appear on the target under /dev/name/local/.
 */
#ifndef LC_NAMES_H
#define LC_NAMES_H

#define LC_NAME_TELEMETRY        "lc_telemetry_rm"
#define LC_NAME_SENSOR_SIM       "lc_sensor_sim"
#define LC_NAME_HEALTH_MON       "lc_health_mon"
#define LC_NAME_WX_MON           "lc_wx_mon"
#define LC_NAME_PROP_MON         "lc_prop_mon"
#define LC_NAME_RANGE_MON        "lc_range_mon"
#define LC_NAME_GND_MON          "lc_gnd_mon"
#define LC_NAME_WINDOW_MON       "lc_window_mon"
#define LC_NAME_CREW_MON         "lc_crew_mon"
#define LC_NAME_PROPULSION       "lc_propulsion"
#define LC_NAME_STAGING          "lc_staging"
#define LC_NAME_GNC              "lc_gnc"
#define LC_NAME_FLIGHT_DIRECTOR  "lc_flight_director"

/* small IDs used inside pulses (heartbeats, alerts) */
typedef enum {
    LC_ID_NONE = 0,
    LC_ID_TELEMETRY,
    LC_ID_SENSOR_SIM,
    LC_ID_HEALTH_MON,
    LC_ID_WX_MON,
    LC_ID_PROP_MON,
    LC_ID_RANGE_MON,
    LC_ID_GND_MON,
    LC_ID_WINDOW_MON,
    LC_ID_CREW_MON,
    LC_ID_PROPULSION,
    LC_ID_STAGING,
    LC_ID_GNC,
    LC_ID_FLIGHT_DIRECTOR,
    LC_ID_GROUND_CONSOLE,
    LC_ID_FAULT_INJECTOR,
    LC_ID_COUNT
} lc_proc_id_t;

/* scheduling priorities (use with:  on -p <prio> ./program) */
#define LC_PRIO_RANGE_MON        60
#define LC_PRIO_GNC              55
#define LC_PRIO_CREW_MON         55
#define LC_PRIO_PROP_MON         50
#define LC_PRIO_PROPULSION       50
#define LC_PRIO_SENSOR_SIM       50
#define LC_PRIO_STAGING          48
#define LC_PRIO_FLIGHT_DIRECTOR  45
#define LC_PRIO_WINDOW_MON       45
#define LC_PRIO_HEALTH_MON       40
#define LC_PRIO_GND_MON          35
#define LC_PRIO_WX_MON           30
#define LC_PRIO_TELEMETRY        10

#endif /* LC_NAMES_H */
