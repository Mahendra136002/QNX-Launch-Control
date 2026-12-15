/*
 * lc_staging.c - Separation events (simulated pyrotechnics).
 *
 * Server name : lc_staging       Priority : 48
 *
 * LC_SEPARATE with subtype:
 *   LC_SEP_STAGE    drop stage 1   (only with engines off)
 *   LC_SEP_FAIRING  drop fairing   (only above staging.fairing_min_alt_km)
 *   LC_SEP_PAYLOAD  release payload (stage 2, engines off)
 * Refused commands answer NO_GO with the reason, so the director can tell
 * the operator why. Every separation goes UP as an EVENT pulse.
 *
 * Usage: lc_staging [limits.cfg]
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

#define TICK_MS       100
#define HEARTBEAT_MS  100

typedef struct {
    lc_server_t *srv;
    lc_state_t  *st;
    float        fairing_min_alt_m;
} stg_ctx_t;

static void event(stg_ctx_t *c, int ev)
{
    printf("[staging] EVENT: %s\n", lc_event_str(ev));
    fflush(stdout);
    lc_server_notify(c->srv, LC_PULSE_EVENT, lc_pack(LC_ID_STAGING, ev, 0));
}

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    stg_ctx_t *c = ctx;
    lc_reply_t r = { .status = LC_ACK };

    if (req->type == LC_STATUS_QUERY) {
        r.status = LC_GO;
        lc_reply(rcvid, &r);
        return;
    }
    if (req->type != LC_SEPARATE) {
        MsgError(rcvid, ENOSYS);
        return;
    }

    lc_state_lock(c->st);
    lc_data_t *d = &c->st->d;
    int ev = LC_EV_NONE;

    switch (req->subtype) {
    case LC_SEP_STAGE:
        if (d->veh.stage != 1 || d->prop.engines_running) {
            r.status = LC_NO_GO; r.reason = LC_R_WRONG_STATE;
        } else {
            d->veh.stage = 2;
            ev = LC_EV_STAGE_SEP;
        }
        break;
    case LC_SEP_FAIRING:
        if (!d->veh.fairing_attached) {
            r.status = LC_NO_GO; r.reason = LC_R_WRONG_STATE;
        } else if (d->veh.alt_m < c->fairing_min_alt_m) {
            r.status = LC_NO_GO; r.reason = LC_R_FAIRING_ALT;
            r.measured = (float)(d->veh.alt_m / 1000.0);
            r.limit = c->fairing_min_alt_m / 1000.0f;
        } else {
            d->veh.fairing_attached = 0;
            ev = LC_EV_FAIRING_SEP;
        }
        break;
    case LC_SEP_PAYLOAD:
        if (d->veh.stage != 2 || d->prop.engines_running || !d->veh.payload_attached) {
            r.status = LC_NO_GO; r.reason = LC_R_WRONG_STATE;
        } else {
            d->veh.payload_attached = 0;
            ev = LC_EV_PAYLOAD_SEP;
        }
        break;
    default:
        r.status = LC_ERR;
        break;
    }
    lc_state_unlock(c->st);

    if (ev != LC_EV_NONE)
        event(c, ev);
    else if (r.status == LC_NO_GO)
        printf("[staging] separation %d refused: %s\n", req->subtype, lc_reason_str(r.reason));
    fflush(stdout);
    lc_reply(rcvid, &r);
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv; (void)ctx;
    if (p->code == LC_PULSE_TICK)
        lc_heartbeat_ensure(LC_ID_STAGING, HEARTBEAT_MS);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static stg_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[staging] %s not found, using built-in values\n", cfg_path);
    c.fairing_min_alt_m = lc_cfg_float(cfg, "staging.fairing_min_alt_km", 100.0f) * 1000.0f;
    lc_cfg_free(cfg);

    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    c.srv = lc_server_create(LC_NAME_STAGING);
    if (c.srv == NULL)
        return EXIT_FAILURE;

    if (lc_timer_pulse(lc_server_self_coid(c.srv), LC_PULSE_TICK, 0, TICK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[staging] ready: fairing separation allowed above %.0f km\n",
           c.fairing_min_alt_m / 1000.0f);
    fflush(stdout);

    lc_server_run(c.srv, on_msg, on_pulse, &c);
    lc_server_destroy(c.srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
