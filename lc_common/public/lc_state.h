/*
 * lc_state.h - Layout of the shared-memory state vector.
 *
 * Who writes what (everyone else only reads):
 *   flight_director : mission_time_s (before liftoff), phase, win.slip_s, board
 *   sensor_sim      : mission_time_s (after liftoff), veh.* physics, prop masses,
 *                     chamber pressures, temperatures
 *   propulsion      : prop.engines_running, prop.throttle_pct
 *   staging         : veh.stage, veh.fairing_attached, veh.payload_attached
 *   gnc             : veh.pitch_cmd_deg
 *   fault_injector  : any field, for testing
 *
 * Always take a snapshot under the mutex (lc_state_snapshot) instead of
 * reading fields one by one, so you never see half-updated data.
 * Shared-memory object name on the target: /dev/shmem/lc_state
 */
#ifndef LC_STATE_H
#define LC_STATE_H

#include <stdint.h>
#include <pthread.h>

#include "lc_msgs.h"

#define LC_SHM_NAME     "/lc_state"
#define LC_STATE_MAGIC  0x4C435332u   /* "LCS2": set once the creator finished init */
#define LC_NUM_ENGINES  3             /* first-stage engines */

typedef enum {
    LC_PH_IDLE = 0, LC_PH_PRELAUNCH, LC_PH_TERMINAL_COUNT, LC_PH_AUTO_SEQUENCE,
    LC_PH_IGNITION, LC_PH_LIFTOFF, LC_PH_MAX_Q, LC_PH_MECO, LC_PH_STAGE_SEP,
    LC_PH_STAGE2_IGNITION, LC_PH_FAIRING_SEP, LC_PH_SECO, LC_PH_ORBIT_INSERTION,
    LC_PH_PAYLOAD_DEPLOY, LC_PH_HOLD, LC_PH_ABORT, LC_PH_SCRUB, LC_PH_COUNT
} lc_phase_t;

/* thermal zones (watched by prop_mon) */
typedef enum {
    LC_ZONE_ENGINE = 0, LC_ZONE_TURBOPUMP, LC_ZONE_AVIONICS, LC_ZONE_BATTERY,
    LC_ZONE_COUNT
} lc_zone_t;

typedef enum {
    LC_TL_NORMAL = 0, LC_TL_WARNING, LC_TL_CAUTION, LC_TL_CRITICAL
} lc_temp_level_t;

typedef struct {
    /* timing and phase */
    double   mission_time_s;        /* negative before T-0                    */
    int32_t  phase;                 /* lc_phase_t                             */
    uint32_t update_seq;            /* bumped on every sensor_sim update      */

    /* vehicle state */
    struct {
        double  alt_m, downrange_m;         /* position                         */
        double  hvel_mps, vvel_mps;         /* horizontal / vertical velocity   */
        double  vel_mps, accel_mps2;
        double  mass_kg, q_pa;              /* dynamic pressure                 */
        double  apogee_km, perigee_km;      /* current orbit (from sensor_sim)  */
        float   pitch_deg, pitch_cmd_deg;   /* 90 = straight up                 */
        float   prop1_kg, prop2_kg;         /* propellant left per stage        */
        int32_t stage;                      /* 1 or 2                           */
        uint8_t fairing_attached, payload_attached, pad[2];
    } veh;

    /* 2. propulsion and fuel */
    struct {
        float   fuel_load_pct, lox_load_pct;
        float   fuel_tank_kpa, lox_tank_kpa;
        float   lox_temp_c;
        float   throttle_pct;
        float   chamber_press_pct[LC_NUM_ENGINES];
        uint8_t chilldown_done, tvc_selftest_ok, engines_running;
        uint8_t engine_fault;               /* test: 1..3 = that engine weak    */
    } prop;

    /* thermal zones, index with lc_zone_t */
    float temp_c[LC_ZONE_COUNT];

    /* 1. weather */
    struct {
        float   surface_wind_kt, shear_index, lightning_nmi, min_since_strike;
        float   ceiling_ft, air_temp_c;
        uint8_t precip, anvil_nearby, pad[2];
    } wx;

    /* 3. range safety and airspace */
    struct {
        uint8_t fts_armed, fts_selftest_ok;
        uint8_t corridor_violation;         /* test: 1 = vehicle off course     */
        uint8_t pad;
        float   fts_battery_pct, fts_rx_margin_db;
        int32_t aircraft_in_zone, vessels_in_zone, radars_tracking;
    } range;

    /* 4. telemetry, tracking, ground */
    struct {
        float   link_margin_db, frame_loss_pct;
        int32_t stations_locked;
        uint8_t ground_power, ups_online, recorder_running, pad;
    } gnd;

    /* 5. orbital mechanics and launch window
     *    window times are relative to the PLANNED T-0; slip_s is how far
     *    holds have pushed the actual T-0 (written by the director) */
    struct {
        double  window_open_s, window_close_s;
        double  slip_s;
        float   pred_apogee_err_km, pred_incl_err_deg;
        uint8_t targets_crc_ok, in_cola_blackout, pad[2];
    } win;

    /* 6. crew systems */
    struct {
        float   cabin_kpa, o2_pct, co2_pct;
        uint8_t crewed, hatch_sealed, access_arm_retracted, las_armed, comm_ok, pad[3];
    } crew;

    /* last Go/No-Go board (written by the director, read by telemetry_rm) */
    lc_board_t board;
} lc_data_t;

/* the shared-memory object itself */
typedef struct {
    volatile uint32_t magic;
    pthread_mutex_t   lock;     /* process-shared, priority inheritance */
    lc_data_t         d;
} lc_state_t;

/* phases where the vehicle is flying */
static inline int lc_in_flight(int phase)
{
    return phase >= LC_PH_LIFTOFF && phase <= LC_PH_PAYLOAD_DEPLOY;
}

#endif /* LC_STATE_H */
