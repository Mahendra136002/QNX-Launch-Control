/*
 * lc_pulses.h - Pulse codes and helpers to pack data into a pulse value.
 *
 * Pulses are used for everything that goes UP the send hierarchy
 * (alerts, heartbeats, timer ticks) because MsgSendPulse() never blocks.
 * A pulse carries one 32-bit value; lc_pack() puts three fields in it:
 *     [ a : 8 bits ][ b : 8 bits ][ c : 16 bits signed ]
 */
#ifndef LC_PULSES_H
#define LC_PULSES_H

#include <stdint.h>
#include <sys/neutrino.h>

enum {
    LC_PULSE_TICK = _PULSE_CODE_MINAVAIL, /* own periodic timer                       */
    LC_PULSE_HEARTBEAT,   /* value = sender's lc_proc_id_t                             */
    LC_PULSE_REDLINE,     /* value = lc_pack(proc_id, reason, measured x10)            */
    LC_PULSE_CLEAR,       /* value = lc_pack(proc_id, 0, 0): check back to GO          */
    LC_PULSE_TEMP_ALERT,  /* value = lc_pack(zone, level, temp_c)                      */
    LC_PULSE_ABORT,       /* value = lc_pack(proc_id, reason, 0)                       */
    LC_PULSE_PHASE,       /* value = lc_pack(new phase, 0, mission seconds)            */
    LC_PULSE_WINDOW,      /* value = 1 window opened, 0 window closed                  */
    LC_PULSE_CLOCK,       /* value = mission time in whole seconds (countdown calls)   */
    LC_PULSE_EVENT,       /* value = lc_pack(proc_id, lc_event_t, 0)                   */
    LC_PULSE_CMD          /* value = lc_msg_type_t (HOLD/RESUME/SCRUB/ABORT) from
                             /dev/rocket/cmd, sent by telemetry_rm to the director      */
};

/* flight events reported by propulsion, staging and gnc */
typedef enum {
    LC_EV_NONE = 0,
    LC_EV_IGNITION,         /* engines commanded on                     */
    LC_EV_SHUTDOWN,         /* engines commanded off (pad or abort)     */
    LC_EV_MECO,             /* main engine cutoff (stage 1)             */
    LC_EV_SECO,             /* second engine cutoff (stage 2)           */
    LC_EV_DEPLETION,        /* stage ran out of propellant              */
    LC_EV_STAGE_SEP,
    LC_EV_FAIRING_SEP,
    LC_EV_PAYLOAD_SEP
} lc_event_t;

static inline int32_t lc_pack(int a, int b, int c)
{
    if (c >  32767) c =  32767;
    if (c < -32768) c = -32768;
    return (int32_t)(((uint32_t)(a & 0xFF) << 24) |
                     ((uint32_t)(b & 0xFF) << 16) |
                     ((uint32_t)c & 0xFFFFu));
}

static inline int lc_unpack_a(int32_t v) { return ((uint32_t)v >> 24) & 0xFF; }
static inline int lc_unpack_b(int32_t v) { return ((uint32_t)v >> 16) & 0xFF; }
static inline int lc_unpack_c(int32_t v) { return (int16_t)((uint32_t)v & 0xFFFFu); }

#endif /* LC_PULSES_H */
