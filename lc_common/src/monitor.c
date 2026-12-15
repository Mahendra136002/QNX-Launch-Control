/*
 * monitor.c - Shared skeleton for the Go/No-Go monitors.
 *
 * A monitor program only provides evaluate(): "given this snapshot of the
 * shared state, am I GO, and if not, which check failed first?"
 * This file does the rest:
 *   - registers the server name and attaches the shared state
 *   - scans at scan_hz on a kernel timer pulse
 *   - pushes REDLINE / CLEAR pulses to subscribers whenever the result changes
 *   - answers LC_STATUS_QUERY with a FRESH evaluation
 *   - keeps the heartbeat to health_mon alive
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

#define HEARTBEAT_MS 100

typedef struct {
    const lc_monitor_def_t *def;
    lc_state_t *st;
    int last_status, last_reason;
} mon_rt_t;

static void mon_scan(lc_server_t *srv, mon_rt_t *m)
{
    lc_data_t d;
    lc_state_snapshot(m->st, &d);

    if (m->def->on_scan != NULL)
        m->def->on_scan(srv, &d, m->def->ctx);

    lc_reply_t r = { .status = LC_GO };
    m->def->evaluate(&d, &r, m->def->ctx);

    if (r.status != m->last_status || r.reason != m->last_reason) {
        const char *who = lc_proc_name(m->def->id);
        if (r.status == LC_NO_GO) {
            printf("[%s] REDLINE: %s (measured %.2f, limit %.2f)\n",
                   who, lc_reason_str(r.reason), r.measured, r.limit);
            lc_server_notify(srv, LC_PULSE_REDLINE,
                             lc_pack(m->def->id, r.reason, (int)lrintf(r.measured * 10.0f)));
        } else if (m->last_status == LC_NO_GO) {
            printf("[%s] back to %s\n", who, lc_status_str(r.status));
            lc_server_notify(srv, LC_PULSE_CLEAR, lc_pack(m->def->id, 0, 0));
        }
        fflush(stdout);
        m->last_status = r.status;
        m->last_reason = r.reason;
    }

    lc_heartbeat_ensure(m->def->id, HEARTBEAT_MS);
}

static void mon_on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    if (p->code == LC_PULSE_TICK)
        mon_scan(srv, (mon_rt_t *)ctx);
}

static void mon_on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    mon_rt_t *m = ctx;

    if (req->type != LC_STATUS_QUERY) {
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_data_t d;
    lc_state_snapshot(m->st, &d);           /* fresh data, not the last scan */
    lc_reply_t r = { .status = LC_GO };
    m->def->evaluate(&d, &r, m->def->ctx);
    lc_reply(rcvid, &r);
}

int lc_monitor_run(const lc_monitor_def_t *def)
{
    mon_rt_t *m = calloc(1, sizeof *m);
    if (m == NULL)
        return EXIT_FAILURE;
    m->def = def;
    m->last_status = LC_GO;
    m->last_reason = LC_R_NONE;

    m->st = lc_state_attach(1);
    if (m->st == NULL)
        return EXIT_FAILURE;

    lc_server_t *srv = lc_server_create(def->name);
    if (srv == NULL)
        return EXIT_FAILURE;

    unsigned period = def->scan_hz ? 1000u / def->scan_hz : 100u;
    if (lc_timer_pulse(lc_server_self_coid(srv), LC_PULSE_TICK, 0, period, NULL) == -1)
        return EXIT_FAILURE;

    printf("[%s] ready: name '%s', scanning at %u Hz\n",
           lc_proc_name(def->id), def->name, def->scan_hz);
    fflush(stdout);

    lc_server_run(srv, mon_on_msg, mon_on_pulse, m);

    lc_server_destroy(srv);
    lc_state_detach(m->st);
    free(m);
    return EXIT_SUCCESS;
}
