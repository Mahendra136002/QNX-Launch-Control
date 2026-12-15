/*
 * lc_msgs.h - Message types, request/reply structs, status and reason codes.
 *
 * Every message a client sends with MsgSend() starts with lc_req_t.
 * Every server replies with lc_reply_t.
 * Message type codes start above _IO_MAX so they never collide with
 * QNX system messages (_IO_CONNECT, _IO_READ, ...).
 */
#ifndef LC_MSGS_H
#define LC_MSGS_H

#include <stdint.h>
#include <sys/iomsg.h>

#define LC_MSG_BASE (_IO_MAX + 1)

typedef enum {
    /* handled automatically by every server (server_loop.c) */
    LC_PING = LC_MSG_BASE,  /* reply: ACK                                   */
    LC_SUBSCRIBE,           /* value = client's chid; server pulses it alerts */

    /* Go/No-Go poll: all six monitors */
    LC_STATUS_QUERY,        /* reply: GO / NO_GO / NA + reason + values     */

    /* commands to actuators (director/gnc -> propulsion, staging) */
    LC_IGNITE,
    LC_SHUTDOWN,
    LC_THROTTLE,            /* value = throttle percent                     */
    LC_SEPARATE,            /* subtype = lc_sep_t                           */

    /* commands from ground console to flight director */
    LC_START_COUNT,         /* value = start time (negative s) or 0 = default */
    LC_HOLD,
    LC_RESUME,
    LC_SCRUB,
    LC_GET_BOARD,           /* subtype = LC_BOARD_LAST / LC_BOARD_POLL_NOW  */
    LC_ABORT,               /* operator abort                               */

    /* gnd_mon -> health_mon */
    LC_GET_HEALTH           /* reply: GO if every known process is alive    */
} lc_msg_type_t;

/* LC_SEPARATE subtypes */
typedef enum { LC_SEP_STAGE = 1, LC_SEP_FAIRING = 2, LC_SEP_PAYLOAD = 3 } lc_sep_t;

/* reply status */
enum {
    LC_GO    = 0,
    LC_NO_GO = 1,
    LC_NA    = 2,   /* check does not apply to this mission */
    LC_ACK   = 3,
    LC_ERR   = 4,
    LC_SKIP  = 5    /* check disabled in config (development only) */
};

/* reason codes: why a check is NO_GO (kept < 256 so they fit in a pulse) */
enum {
    LC_R_NONE = 0,
    LC_R_TIMEOUT,           /* no reply within deadline (fail-safe NO_GO)   */
    LC_R_COMM,              /* server gone / message failed                 */

    /* 1. weather */
    LC_R_WX_WIND = 10, LC_R_WX_SHEAR, LC_R_WX_LIGHTNING, LC_R_WX_CEILING,
    LC_R_WX_ANVIL, LC_R_WX_PRECIP, LC_R_WX_TEMP,

    /* 2. propulsion and fuel (+ thermal) */
    LC_R_FUEL_LOAD = 30, LC_R_LOX_LOAD, LC_R_FUEL_TANK_PRESS, LC_R_LOX_TANK_PRESS,
    LC_R_LOX_TEMP, LC_R_CHILLDOWN, LC_R_TVC,
    LC_R_TEMP_ENGINE, LC_R_TEMP_TURBOPUMP, LC_R_TEMP_AVIONICS, LC_R_TEMP_BATTERY,

    /* 3. range safety and airspace */
    LC_R_FTS_NOT_ARMED = 50, LC_R_FTS_SELFTEST, LC_R_FTS_BATTERY, LC_R_FTS_RX_MARGIN,
    LC_R_AIRSPACE, LC_R_MARITIME, LC_R_RADARS,

    /* 4. telemetry, tracking, ground */
    LC_R_LINK_MARGIN = 70, LC_R_FRAME_LOSS, LC_R_TRACKING, LC_R_GROUND_POWER,
    LC_R_UPS, LC_R_RECORDER, LC_R_HEARTBEAT,

    /* 5. orbital mechanics and launch window */
    LC_R_OUTSIDE_WINDOW = 90, LC_R_TARGET_CRC, LC_R_INSERTION_APOGEE,
    LC_R_INSERTION_INCL, LC_R_COLA_BLACKOUT,

    /* 6. crew systems */
    LC_R_CABIN_PRESS = 110, LC_R_O2, LC_R_CO2, LC_R_HATCH, LC_R_ACCESS_ARM,
    LC_R_LAS, LC_R_CREW_COMM,

    /* flight */
    LC_R_ENGINE_CHAMBER = 130,  /* chamber pressure too low (ignition check)  */
    LC_R_CORRIDOR,              /* vehicle outside safety corridor            */
    LC_R_ORBIT_NOT_ACHIEVED,
    LC_R_FAIRING_ALT,           /* fairing separation below safe altitude     */
    LC_R_WRONG_STATE,           /* command not valid right now                */
    LC_R_OPERATOR               /* operator command                           */
};

/* request: what every client sends */
typedef struct {
    uint16_t type;      /* lc_msg_type_t                  */
    uint16_t subtype;   /* command-specific               */
    int32_t  value;     /* command-specific integer       */
    float    fvalue;    /* command-specific float         */
} lc_req_t;

/* reply: what every server sends back */
typedef struct {
    int32_t status;     /* LC_GO, LC_NO_GO, LC_NA, LC_ACK, LC_ERR    */
    int32_t reason;     /* LC_R_* : first failing check, or NONE      */
    float   measured;   /* the value that decided the result          */
    float   limit;      /* the limit it was compared against          */
} lc_reply_t;

/* ---------------- Go/No-Go board (flight director) ---------------- */

/* the six checks, in the fixed order the director polls them */
enum {
    LC_CHK_WEATHER = 0, LC_CHK_PROPULSION, LC_CHK_RANGE,
    LC_CHK_GROUND, LC_CHK_WINDOW, LC_CHK_CREW,
    LC_NUM_CHECKS
};

/* LC_GET_BOARD subtypes */
enum { LC_BOARD_LAST = 0, LC_BOARD_POLL_NOW = 1 };

typedef struct {
    int32_t status;         /* LC_GO, LC_NO_GO, LC_NA, LC_SKIP   */
    int32_t reason;
    float   measured;
    float   limit;
    float   latency_us;     /* round trip of this poll message   */
} lc_check_t;

/* reply to LC_GET_BOARD (bigger than lc_reply_t: use lc_send_raw) */
typedef struct {
    double     mission_time_s;
    int32_t    phase;           /* lc_phase_t                         */
    int32_t    poll_count;      /* how many polls have run            */
    int32_t    all_go;          /* 1 if the last poll was all GO/NA   */
    int32_t    hold_source;     /* check index, or -1 = operator      */
    int32_t    hold_reason;     /* LC_R_* that caused the hold        */
    lc_check_t check[LC_NUM_CHECKS];
} lc_board_t;

#endif /* LC_MSGS_H */
