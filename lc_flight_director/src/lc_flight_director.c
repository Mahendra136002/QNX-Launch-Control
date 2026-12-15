/*
 * lc_flight_director.c - Countdown, Go/No-Go poll and flight sequencer.
 *
 * Server name : lc_flight_director     Priority : 45
 *
 * SERVER for the ground console:
 *     LC_START_COUNT, LC_HOLD, LC_RESUME, LC_SCRUB, LC_ABORT, LC_GET_BOARD
 *     (the same HOLD/RESUME/SCRUB/ABORT also arrive as pulses from
 *      /dev/rocket/cmd via telemetry_rm)
 * CLIENT of (all LOWER in the send hierarchy, so no deadlock):
 *     the six monitors   LC_STATUS_QUERY in fixed order, 200 ms deadline,
 *                        no answer = NO_GO (fail safe)
 *     propulsion         IGNITE / SHUTDOWN / THROTTLE / STATUS_QUERY
 *     staging            SEPARATE stage / fairing / payload
 * Receives pulses (it subscribes to every monitor, actuator and health_mon):
 *     REDLINE, CLEAR, TEMP_ALERT, ABORT, EVENT   and forwards them all up
 *     to its own subscribers (the ground console).
 *
 * Countdown (all times in limits.cfg):
 *   T-15:00  count starts, clock runs director.time_scale x real time
 *   T-10:00  built-in hold + final Go/No-Go poll -> continues if all GO
 *   T-01:00  auto-sequence: any redline = automatic hold
 *   T-00:03  ignition; any redline now = PAD ABORT (engines safed)
 *   T-00:00  liftoff only if every engine is above the chamber limit
 *   A hold after T-10:00 recycles the count to T-10:00 on resume.
 *   Every hold uses up launch window (win.slip_s; window_mon checks it).
 *
 * Flight (sensor_sim owns the clock from liftoff):
 *   LIFTOFF -> MAX_Q (throttle down) -> MECO -> STAGE_SEP -> STAGE2_IGNITION
 *   -> FAIRING_SEP -> SECO -> ORBIT_INSERTION (perigee check) -> PAYLOAD_DEPLOY
 *   Range-safety ABORT pulse or operator abort -> engines off, ABORT.
 *
 * Usage: lc_flight_director [limits.cfg]
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>

#include "lc_common.h"

#define TICK_MS       100
#define HEARTBEAT_MS  100
#define ACT_DEADLINE  200      /* ms, commands to propulsion / staging */

typedef struct {
    lc_server_t *srv;
    lc_state_t  *st;

    /* configuration */
    double   count_start_s, time_scale, final_poll_s, auto_seq_s, ignition_s;
    unsigned deadline_ms;
    int      required[LC_NUM_CHECKS];
    double   maxq_on_pa, maxq_throttle, min_perigee_km, fairing_alt_m, payload_delay_s;

    /* connections (-1 = not connected) */
    int      mon_coid[LC_NUM_CHECKS];
    int      prop_coid, stg_coid;
    int      health_coid;       /* only to receive its REDLINE/CLEAR pulses */
    unsigned ticks;

    /* countdown state */
    double   t;                 /* mission time, s */
    int      phase;
    int      counting;          /* countdown clock running (director owns clock) */
    int      flying;            /* after liftoff (sensor_sim owns clock)         */
    int      final_poll_done;
    double   slip_s;            /* how far holds pushed T-0 */

    /* flight state */
    int      throttled;
    double   q_peak;
    double   meco_t, sep_t, seco_t, ins_t;
    double   last_call_t;
    uint32_t last_seq;
    int      stale_ticks;

    lc_board_t board;
} fd_ctx_t;

/* ------------------------------------------------------------------ */
/* helpers                                                             */
/* ------------------------------------------------------------------ */

static const char *tm(double t)
{
    static char buf[16];
    return lc_fmt_tminus(t, buf, sizeof buf);
}

static int clamp_s(double t)
{
    long v = lrint(t);
    if (v >  32767) v =  32767;
    if (v < -32768) v = -32768;
    return (int)v;
}

/* write what the director owns into shared memory */
static void publish(fd_ctx_t *c)
{
    lc_state_lock(c->st);
    if (!lc_in_flight(c->phase) && c->phase != LC_PH_ABORT)
        c->st->d.mission_time_s = c->t;     /* in flight sensor_sim owns the clock */
    c->st->d.phase    = c->phase;
    c->st->d.win.slip_s = c->slip_s;
    c->st->d.board    = c->board;
    lc_state_unlock(c->st);
}

static void set_phase(fd_ctx_t *c, int ph)
{
    if (ph == c->phase)
        return;
    c->phase = ph;
    c->board.phase = ph;
    publish(c);
    printf("[director] %s  PHASE -> %s\n", tm(c->t), lc_phase_str(ph));
    fflush(stdout);
    lc_server_notify(c->srv, LC_PULSE_PHASE, lc_pack(ph, 0, clamp_s(c->t)));
}

/* connect once to a lower server and subscribe to its pulses */
static int connect_sub(fd_ctx_t *c, int *coid, const char *name)
{
    if (*coid != -1)
        return 0;
    int k = name_open(name, 0);
    if (k == -1)
        return -1;
    if (lc_subscribe(k, lc_server_chid(c->srv), c->deadline_ms) == -1)
        printf("[director] warning: could not subscribe to %s\n", name);
    *coid = k;
    printf("[director] connected to %s\n", name);
    return 0;
}

static void drop(int *coid)
{
    if (*coid != -1) {
        name_close(*coid);
        *coid = -1;
    }
}

/* command to propulsion / staging; returns reply status */
static int actuator(fd_ctx_t *c, int *coid, const char *name,
                    int type, int subtype, int value, lc_reply_t *r)
{
    if (connect_sub(c, coid, name) == -1) {
        r->status = LC_NO_GO; r->reason = LC_R_COMM;
        printf("[director] %s not running!\n", name);
        return r->status;
    }
    lc_req_t q = { .type = (uint16_t)type, .subtype = (uint16_t)subtype, .value = value };
    if (lc_send(*coid, &q, r, ACT_DEADLINE) == -1 && r->reason == LC_R_COMM)
        drop(coid);
    return r->status;
}

static int propulsion(fd_ctx_t *c, int type, int value, lc_reply_t *r)
{
    return actuator(c, &c->prop_coid, LC_NAME_PROPULSION, type, 0, value, r);
}

static int staging(fd_ctx_t *c, int what, lc_reply_t *r)
{
    return actuator(c, &c->stg_coid, LC_NAME_STAGING, LC_SEPARATE, what, 0, r);
}

/* ------------------------------------------------------------------ */
/* Go/No-Go poll                                                       */
/* ------------------------------------------------------------------ */

static void print_board(const fd_ctx_t *c)
{
    const lc_board_t *b = &c->board;
    printf("\n[director] ===== GO/NO-GO POLL #%d at %s =====\n", b->poll_count, tm(c->t));
    for (int i = 0; i < LC_NUM_CHECKS; i++) {
        const lc_check_t *k = &b->check[i];
        printf("  %d %-11s %-6s %-36s", i + 1, lc_check_name(i), lc_status_str(k->status),
               k->status == LC_SKIP ? "disabled in config" : lc_reason_str(k->reason));
        if (k->status == LC_NO_GO && k->reason > LC_R_COMM)
            printf(" meas %.2f / lim %.2f", k->measured, k->limit);
        if (k->status != LC_SKIP)
            printf("  [%.0f us]", k->latency_us);
        printf("\n");
    }
    printf("  RESULT: %s\n\n", b->all_go ? "GO FOR LAUNCH" : "NO-GO");
    fflush(stdout);
}

/* polls the six monitors IN ORDER; returns 1 if all GO (or N/A / SKIP) */
static int run_poll(fd_ctx_t *c, int *first_fail)
{
    lc_board_t *b = &c->board;
    b->poll_count++;
    b->all_go = 1;
    *first_fail = -1;

    for (int i = 0; i < LC_NUM_CHECKS; i++) {
        lc_check_t *k = &b->check[i];
        memset(k, 0, sizeof *k);

        if (!c->required[i]) {
            k->status = LC_SKIP;
            continue;
        }

        lc_reply_t r = { 0 };
        uint64_t t0 = ClockCycles();

        lc_req_t q = { .type = LC_STATUS_QUERY };
        r.status = LC_NO_GO;                /* not running = NO_GO */
        r.reason = LC_R_COMM;
        for (int attempt = 0; attempt < 2; attempt++) {
            if (connect_sub(c, &c->mon_coid[i], lc_check_server(i)) == -1)
                break;
            if (lc_send(c->mon_coid[i], &q, &r, c->deadline_ms) == 0 || r.reason != LC_R_COMM)
                break;
            drop(&c->mon_coid[i]);          /* stale connection (monitor restarted): retry once */
        }

        k->latency_us = (float)lc_cycles_to_us(ClockCycles() - t0);
        k->status   = r.status;
        k->reason   = r.reason;
        k->measured = r.measured;
        k->limit    = r.limit;

        if (r.status != LC_GO && r.status != LC_NA && b->all_go) {
            b->all_go = 0;
            *first_fail = i;
        }
    }

    b->mission_time_s = c->t;
    publish(c);
    print_board(c);
    return b->all_go;
}

/* ------------------------------------------------------------------ */
/* holds, aborts                                                       */
/* ------------------------------------------------------------------ */

static int check_of_proc(int id)
{
    static const int id_of[LC_NUM_CHECKS] = {
        LC_ID_WX_MON, LC_ID_PROP_MON, LC_ID_RANGE_MON,
        LC_ID_GND_MON, LC_ID_WINDOW_MON, LC_ID_CREW_MON };
    for (int i = 0; i < LC_NUM_CHECKS; i++)
        if (id_of[i] == id)
            return i;
    return -1;
}

static void enter_hold(fd_ctx_t *c, int source, int reason, const char *who)
{
    if (c->phase == LC_PH_HOLD)
        return;
    c->counting = 0;
    c->board.hold_source = source;
    c->board.hold_reason = reason;
    printf("[director] %s  HOLD HOLD HOLD - %s: %s\n", tm(c->t),
           who ? who : (source >= 0 ? lc_check_name(source) : "operator"),
           lc_reason_str(reason));
    set_phase(c, LC_PH_HOLD);
}

static void do_abort(fd_ctx_t *c, int reason, const char *who)
{
    if (c->phase == LC_PH_ABORT)
        return;
    lc_reply_t r;
    propulsion(c, LC_SHUTDOWN, 0, &r);          /* safe the engines first */
    c->counting = 0;
    c->flying = 0;
    c->board.hold_reason = reason;
    printf("[director] %s  *** %s ABORT - %s: %s ***\n", tm(c->t),
           lc_in_flight(c->phase) ? "FLIGHT" : "PAD", who, lc_reason_str(reason));
    lc_server_notify(c->srv, LC_PULSE_ABORT, lc_pack(LC_ID_FLIGHT_DIRECTOR, reason, 0));
    set_phase(c, LC_PH_ABORT);
}

/* resume needs a fresh poll that is all GO */
static int try_resume(fd_ctx_t *c, lc_reply_t *r)
{
    int fail;
    if (!run_poll(c, &fail)) {
        r->status   = LC_NO_GO;
        r->reason   = c->board.check[fail].reason;
        r->measured = c->board.check[fail].measured;
        r->limit    = c->board.check[fail].limit;
        c->board.hold_source = fail;
        c->board.hold_reason = r->reason;
        publish(c);
        printf("[director] cannot resume: %s NO-GO\n", lc_check_name(fail));
        return -1;
    }
    if (c->t > c->final_poll_s) {               /* held after the final poll */
        printf("[director] recycling count to %s\n", tm(c->final_poll_s));
        c->t = c->final_poll_s;
    }
    c->final_poll_done = (c->t >= c->final_poll_s);
    c->board.hold_source = -1;
    c->board.hold_reason = LC_R_NONE;
    c->counting = 1;
    set_phase(c, c->t >= c->auto_seq_s ? LC_PH_AUTO_SEQUENCE : LC_PH_TERMINAL_COUNT);
    r->status = LC_ACK;
    return 0;
}

static int start_count(fd_ctx_t *c, int start_s)
{
    if (c->phase != LC_PH_IDLE && c->phase != LC_PH_SCRUB &&
        c->phase != LC_PH_ABORT && c->phase != LC_PH_PAYLOAD_DEPLOY)
        return -1;

    c->t = (start_s < 0) ? (double)start_s : c->count_start_s;
    if (c->t > c->auto_seq_s)
        c->t = c->auto_seq_s;                   /* never start inside the last minute */
    c->final_poll_done = (c->t >= c->final_poll_s);
    c->slip_s = 0.0;
    c->flying = 0;
    c->throttled = 0;
    c->q_peak = 0.0;
    c->board.hold_source = -1;
    c->board.hold_reason = LC_R_NONE;
    printf("[director] count started at %s (x%.0f speed)\n", tm(c->t), c->time_scale);

    int fail;
    run_poll(c, &fail);                         /* initial poll: information only */
    c->counting = 1;
    set_phase(c, LC_PH_TERMINAL_COUNT);
    return 0;
}

static void scrub(fd_ctx_t *c)
{
    lc_reply_t r;
    if (c->phase == LC_PH_IGNITION)
        propulsion(c, LC_SHUTDOWN, 0, &r);
    c->counting = 0;
    c->flying = 0;
    printf("[director] %s  SCRUB - launch attempt ended\n", tm(c->t));
    set_phase(c, LC_PH_SCRUB);
}

/* ------------------------------------------------------------------ */
/* countdown                                                           */
/* ------------------------------------------------------------------ */

static void announce(fd_ctx_t *c, double shown)
{
    printf("[director] %s\n", tm(shown));
    fflush(stdout);
    lc_server_notify(c->srv, LC_PULSE_CLOCK, clamp_s(shown));
}

static void countdown_tick(fd_ctx_t *c)
{
    double prev = c->t;
    c->t += (TICK_MS / 1000.0) * c->time_scale;

    /* T-10:00 built-in hold and final Go/No-Go poll */
    if (!c->final_poll_done && prev < c->final_poll_s && c->t >= c->final_poll_s) {
        c->t = c->final_poll_s;
        c->final_poll_done = 1;
        publish(c);
        printf("[director] %s  built-in hold: FINAL GO/NO-GO POLL\n", tm(c->t));
        int fail;
        if (!run_poll(c, &fail)) {
            enter_hold(c, fail, c->board.check[fail].reason, NULL);
            return;
        }
        printf("[director] all stations GO - resuming count\n");
    }

    /* T-01:00 auto-sequence */
    if (c->phase == LC_PH_TERMINAL_COUNT && c->t >= c->auto_seq_s)
        set_phase(c, LC_PH_AUTO_SEQUENCE);

    /* T-00:03 ignition */
    if (c->phase == LC_PH_AUTO_SEQUENCE && c->t >= c->ignition_s) {
        c->t = c->ignition_s;
        publish(c);
        lc_reply_t r;
        if (propulsion(c, LC_IGNITE, 0, &r) != LC_ACK) {
            enter_hold(c, -1, r.reason, "propulsion");
            return;
        }
        set_phase(c, LC_PH_IGNITION);
    }

    /* T-0: release only if every engine is up to pressure */
    if (c->t >= 0.0) {
        c->t = 0.0;
        publish(c);
        lc_reply_t r;
        lc_req_t q = { .type = LC_STATUS_QUERY };
        r.status = LC_NO_GO; r.reason = LC_R_COMM;
        if (connect_sub(c, &c->prop_coid, LC_NAME_PROPULSION) == 0)
            lc_send(c->prop_coid, &q, &r, ACT_DEADLINE);
        if (r.status != LC_GO) {
            printf("[director] engine check failed: %s (%.1f %% < %.1f %%)\n",
                   lc_reason_str(r.reason), r.measured, r.limit);
            do_abort(c, r.reason, "propulsion");
            return;
        }
        c->counting = 0;
        c->flying = 1;
        c->last_call_t = 0.0;
        c->stale_ticks = 0;
        printf("[director] T-00:00:00  *** LIFTOFF ***\n");
        set_phase(c, LC_PH_LIFTOFF);
        return;
    }

    /* calls: every minute, and every second in the last 10 s */
    if (floor(prev / 60.0) != floor(c->t / 60.0))
        announce(c, floor(c->t / 60.0) * 60.0);
    else if (c->t >= -10.0 && floor(prev) != floor(c->t))
        announce(c, floor(c->t));

    publish(c);
}

/* ------------------------------------------------------------------ */
/* flight                                                              */
/* ------------------------------------------------------------------ */

static void flight_tick(fd_ctx_t *c)
{
    lc_data_t d;
    lc_state_snapshot(c->st, &d);
    c->t = d.mission_time_s;
    lc_reply_t r;

    /* is sensor_sim alive? (it owns the clock in flight) */
    if (d.update_seq == c->last_seq) {
        if (++c->stale_ticks == 20)
            printf("[director] WARNING: no vehicle data for 2 s - is lc_sensor_sim running?\n");
    } else {
        c->stale_ticks = 0;
    }
    c->last_seq = d.update_seq;

    switch (c->phase) {
    case LC_PH_LIFTOFF:
        if (d.veh.q_pa > c->maxq_on_pa) {
            propulsion(c, LC_THROTTLE, (int)c->maxq_throttle, &r);
            c->throttled = 1;
            c->q_peak = d.veh.q_pa;
            printf("[director] %s  approaching max-Q (%.1f kPa): throttle %.0f %%\n",
                   tm(c->t), d.veh.q_pa / 1000.0, c->maxq_throttle);
            set_phase(c, LC_PH_MAX_Q);
        }
        break;

    case LC_PH_MAX_Q:
        if (d.veh.q_pa > c->q_peak)
            c->q_peak = d.veh.q_pa;
        if (c->throttled && d.veh.q_pa < 0.80 * c->q_peak) {
            propulsion(c, LC_THROTTLE, 100, &r);
            c->throttled = 0;
            printf("[director] %s  max-Q passed (peak %.1f kPa): throttle up\n",
                   tm(c->t), c->q_peak / 1000.0);
        }
        break;

    case LC_PH_MECO:
        if (c->t >= c->meco_t + 3.0) {
            if (staging(c, LC_SEP_STAGE, &r) == LC_ACK) {
                c->sep_t = c->t;
                set_phase(c, LC_PH_STAGE_SEP);
            }
        }
        break;

    case LC_PH_STAGE_SEP:
        if (c->t >= c->sep_t + 3.0) {
            if (propulsion(c, LC_IGNITE, 0, &r) == LC_ACK)
                set_phase(c, LC_PH_STAGE2_IGNITION);
        }
        break;

    case LC_PH_STAGE2_IGNITION:
        if (d.veh.fairing_attached && d.veh.alt_m > c->fairing_alt_m) {
            if (staging(c, LC_SEP_FAIRING, &r) == LC_ACK)
                set_phase(c, LC_PH_FAIRING_SEP);
        }
        break;

    case LC_PH_SECO:
        if (c->t >= c->seco_t + 2.0) {
            printf("[director] %s  orbit: apogee %.1f km, perigee %.1f km\n",
                   tm(c->t), d.veh.apogee_km, d.veh.perigee_km);
            if (d.veh.perigee_km >= c->min_perigee_km) {
                c->ins_t = c->t;
                set_phase(c, LC_PH_ORBIT_INSERTION);
            } else {
                do_abort(c, LC_R_ORBIT_NOT_ACHIEVED, "flight director");
            }
        }
        break;

    case LC_PH_ORBIT_INSERTION:
        if (c->t >= c->ins_t + c->payload_delay_s) {
            if (staging(c, LC_SEP_PAYLOAD, &r) == LC_ACK) {
                set_phase(c, LC_PH_PAYLOAD_DEPLOY);
                c->flying = 0;
                printf("[director] %s  *** PAYLOAD DEPLOYED - MISSION SUCCESS ***\n", tm(c->t));
            }
        }
        break;

    default:
        break;
    }

    /* mission clock calls every 30 s */
    if (c->flying && floor(c->t / 30.0) != floor(c->last_call_t / 30.0)) {
        printf("[director] %s  alt %.1f km  v %.0f m/s  %s\n", tm(c->t),
               d.veh.alt_m / 1000.0, d.veh.vel_mps, lc_phase_str(c->phase));
        fflush(stdout);
        lc_server_notify(c->srv, LC_PULSE_CLOCK, clamp_s(floor(c->t / 30.0) * 30.0));
    }
    c->last_call_t = c->t;
}

static void tick(fd_ctx_t *c)
{
    if (++c->ticks % 10 == 0 && c->health_coid == -1)     /* once a second */
        connect_sub(c, &c->health_coid, LC_NAME_HEALTH_MON);

    if (c->counting)
        countdown_tick(c);
    else if (c->flying)
        flight_tick(c);
    else if (c->phase == LC_PH_HOLD) {
        /* time passes during a hold: the launch window gets used up */
        c->slip_s += (TICK_MS / 1000.0) * c->time_scale;
        publish(c);
    }
    lc_heartbeat_ensure(LC_ID_FLIGHT_DIRECTOR, HEARTBEAT_MS);
}

/* ------------------------------------------------------------------ */
/* events and alerts                                                   */
/* ------------------------------------------------------------------ */

static void on_event(fd_ctx_t *c, int ev)
{
    lc_data_t d;
    lc_state_snapshot(c->st, &d);

    switch (ev) {
    case LC_EV_MECO:
        if (c->phase == LC_PH_LIFTOFF || c->phase == LC_PH_MAX_Q) {
            c->meco_t = d.mission_time_s;
            set_phase(c, LC_PH_MECO);
        }
        break;
    case LC_EV_SECO:
    case LC_EV_DEPLETION:
        if (c->phase == LC_PH_STAGE2_IGNITION || c->phase == LC_PH_FAIRING_SEP) {
            c->seco_t = d.mission_time_s;
            set_phase(c, LC_PH_SECO);
        }
        break;
    default:
        break;
    }
}

static void on_cmd(fd_ctx_t *c, int cmd)
{
    lc_reply_t r;
    printf("[director] operator command from /dev/rocket/cmd\n");
    switch (cmd) {
    case LC_HOLD:
        if (c->phase == LC_PH_IGNITION)
            do_abort(c, LC_R_OPERATOR, "operator");
        else if (c->counting)
            enter_hold(c, -1, LC_R_OPERATOR, "operator");
        break;
    case LC_RESUME: if (c->phase == LC_PH_HOLD) try_resume(c, &r); break;
    case LC_SCRUB:  if (!c->flying) scrub(c); break;
    case LC_ABORT:  do_abort(c, LC_R_OPERATOR, "operator"); break;
    default: break;
    }
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    fd_ctx_t *c = ctx;
    int v = p->value.sival_int;

    switch (p->code) {
    case LC_PULSE_TICK:
        tick(c);
        break;

    case LC_PULSE_REDLINE: {
        lc_server_notify(srv, p->code, v);              /* forward to ground */
        int proc = lc_unpack_a(v), reason = lc_unpack_b(v);
        printf("[director] REDLINE from %s: %s\n", lc_proc_name(proc), lc_reason_str(reason));
        if (c->phase == LC_PH_IGNITION)
            do_abort(c, reason, lc_proc_name(proc));    /* engines lit: pad abort */
        else if (c->counting)
            enter_hold(c, check_of_proc(proc), reason,
                       check_of_proc(proc) < 0 ? lc_proc_name(proc) : NULL);
        break;
    }

    case LC_PULSE_TEMP_ALERT: {
        lc_server_notify(srv, p->code, v);
        int zone = lc_unpack_a(v), level = lc_unpack_b(v);
        if (c->flying && (zone == LC_ZONE_ENGINE || zone == LC_ZONE_TURBOPUMP)) {
            lc_reply_t r;
            if (level == LC_TL_CRITICAL) {
                do_abort(c, zone == LC_ZONE_ENGINE ? LC_R_TEMP_ENGINE : LC_R_TEMP_TURBOPUMP,
                         "thermal");
            } else if (level == LC_TL_CAUTION) {
                printf("[director] %s caution in flight: throttle 80 %%\n", lc_zone_str(zone));
                propulsion(c, LC_THROTTLE, 80, &r);
            }
        }
        break;
    }

    case LC_PULSE_ABORT:
        lc_server_notify(srv, p->code, v);
        if (c->flying || c->counting)
            do_abort(c, lc_unpack_b(v), lc_proc_name(lc_unpack_a(v)));
        break;

    case LC_PULSE_EVENT:
        lc_server_notify(srv, p->code, v);
        printf("[director] event from %s: %s\n",
               lc_proc_name(lc_unpack_a(v)), lc_event_str(lc_unpack_b(v)));
        on_event(c, lc_unpack_b(v));
        break;

    case LC_PULSE_CLEAR: {
        lc_server_notify(srv, p->code, v);
        /* health_mon says a process is back after a restart: our old
         * connection to it is dead, so reconnect (and re-subscribe) now */
        if (lc_unpack_b(v) == LC_R_HEARTBEAT) {
            int proc = lc_unpack_a(v), chk = check_of_proc(proc);
            if (chk >= 0) {
                drop(&c->mon_coid[chk]);
                connect_sub(c, &c->mon_coid[chk], lc_check_server(chk));
            } else if (proc == LC_ID_PROPULSION) {
                drop(&c->prop_coid);
                connect_sub(c, &c->prop_coid, LC_NAME_PROPULSION);
            } else if (proc == LC_ID_STAGING) {
                drop(&c->stg_coid);
                connect_sub(c, &c->stg_coid, LC_NAME_STAGING);
            }
        }
        break;
    }

    case LC_PULSE_CMD:
        on_cmd(c, v);
        break;

    default:
        break;
    }
    fflush(stdout);
}

/* ------------------------------------------------------------------ */
/* messages from the ground console                                    */
/* ------------------------------------------------------------------ */

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    fd_ctx_t *c = ctx;
    lc_reply_t r = { .status = LC_ACK };

    switch (req->type) {
    case LC_START_COUNT:
        if (start_count(c, req->value) == -1)
            r.status = LC_ERR;
        break;

    case LC_HOLD:
        if (!c->counting) { r.status = LC_ERR; break; }
        if (c->phase == LC_PH_IGNITION)             /* engines lit: cannot hold */
            do_abort(c, LC_R_OPERATOR, "operator");
        else
            enter_hold(c, -1, LC_R_OPERATOR, "operator");
        break;

    case LC_RESUME:
        if (c->phase != LC_PH_HOLD) { r.status = LC_ERR; break; }
        try_resume(c, &r);
        break;

    case LC_SCRUB:
        if (c->flying) { r.status = LC_ERR; break; }
        scrub(c);
        break;

    case LC_ABORT:
        if (!c->counting && !c->flying && c->phase != LC_PH_HOLD) { r.status = LC_ERR; break; }
        do_abort(c, LC_R_OPERATOR, "operator");
        break;

    case LC_GET_BOARD:
        if (req->subtype == LC_BOARD_POLL_NOW) {
            int fail;
            run_poll(c, &fail);
        }
        c->board.mission_time_s = c->t;
        c->board.phase = c->phase;
        MsgReply(rcvid, EOK, &c->board, sizeof c->board);
        return;

    default:
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply(rcvid, &r);
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static fd_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[director] %s not found, using defaults\n", cfg_path);

    c.count_start_s   = lc_cfg_float(cfg, "director.count_start_s", -900.0f);
    c.time_scale      = lc_cfg_float(cfg, "director.time_scale", 10.0f);
    c.final_poll_s    = lc_cfg_float(cfg, "director.final_poll_s", -600.0f);
    c.auto_seq_s      = lc_cfg_float(cfg, "director.auto_seq_s", -60.0f);
    c.ignition_s      = lc_cfg_float(cfg, "director.ignition_s", -3.0f);
    c.deadline_ms     = (unsigned)lc_cfg_int(cfg, "director.poll_deadline_ms", 200);
    c.maxq_on_pa      = lc_cfg_float(cfg, "director.maxq_on_kpa", 20.0f) * 1000.0;
    c.maxq_throttle   = lc_cfg_float(cfg, "director.maxq_throttle_pct", 70.0f);
    c.min_perigee_km  = lc_cfg_float(cfg, "director.min_perigee_km", 150.0f);
    c.fairing_alt_m   = lc_cfg_float(cfg, "director.fairing_sep_alt_km", 110.0f) * 1000.0;
    c.payload_delay_s = lc_cfg_float(cfg, "director.payload_sep_delay_s", 10.0f);

    static const char *const req_keys[LC_NUM_CHECKS] = {
        "poll.weather", "poll.propulsion", "poll.range",
        "poll.ground", "poll.window", "poll.crew"
    };
    for (int i = 0; i < LC_NUM_CHECKS; i++) {
        c.required[i] = lc_cfg_int(cfg, req_keys[i], 1);   /* default: required */
        c.mon_coid[i] = -1;
    }
    c.prop_coid = c.stg_coid = c.health_coid = -1;
    lc_cfg_free(cfg);

    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    c.srv = lc_server_create(LC_NAME_FLIGHT_DIRECTOR);
    if (c.srv == NULL)
        return EXIT_FAILURE;

    c.t = c.count_start_s;
    c.phase = LC_PH_IDLE;
    c.board.hold_source = -1;
    publish(&c);

    /* connect to whoever is already up (the rest at first use) */
    for (int i = 0; i < LC_NUM_CHECKS; i++)
        if (c.required[i])
            connect_sub(&c, &c.mon_coid[i], lc_check_server(i));
    connect_sub(&c, &c.prop_coid, LC_NAME_PROPULSION);
    connect_sub(&c, &c.stg_coid, LC_NAME_STAGING);
    connect_sub(&c, &c.health_coid, LC_NAME_HEALTH_MON);

    if (lc_timer_pulse(lc_server_self_coid(c.srv), LC_PULSE_TICK, 0, TICK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[director] ready: name '%s', IDLE at %s, waiting for START_COUNT\n",
           LC_NAME_FLIGHT_DIRECTOR, tm(c.t));
    fflush(stdout);

    lc_server_run(c.srv, on_msg, on_pulse, &c);

    for (int i = 0; i < LC_NUM_CHECKS; i++)
        drop(&c.mon_coid[i]);
    drop(&c.prop_coid);
    drop(&c.stg_coid);
    drop(&c.health_coid);
    lc_server_destroy(c.srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
