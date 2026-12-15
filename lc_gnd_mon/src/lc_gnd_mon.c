/*
 * lc_gnd_mon.c - Go/No-Go monitor #4: telemetry, tracking and ground systems.
 *
 * Server name : lc_gnd_mon       Priority : 35        Scan : 10 Hz
 *
 * Checks: telemetry link margin, frame loss, tracking stations locked,
 * ground power, UPS, flight data recorder, and - by asking health_mon -
 * that every process is still sending heartbeats.
 *
 * gnd_mon -> health_mon is a message going DOWN the send hierarchy
 * (health_mon never sends messages to anyone), so it cannot deadlock.
 *
 * Usage: lc_gnd_mon [limits.cfg]
 */
#include <stdio.h>
#include <stdlib.h>
#include <sys/dispatch.h>

#include "lc_common.h"

typedef struct {
    float link_min_db, frame_loss_max;
    int   stations_min;
    int   require_health;
    int   health_coid;
} gnd_ctx_t;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

/* returns 1 if all processes alive, 0 if not; *dead = first dead id */
static int health_ok(gnd_ctx_t *c, int *dead)
{
    *dead = -1;
    if (c->health_coid == -1) {
        c->health_coid = name_open(LC_NAME_HEALTH_MON, 0);
        if (c->health_coid == -1)
            return 0;                   /* health_mon not running */
    }
    lc_req_t q = { .type = LC_GET_HEALTH };
    lc_reply_t r;
    if (lc_send(c->health_coid, &q, &r, 50) == -1) {
        if (r.reason == LC_R_COMM) {
            name_close(c->health_coid);
            c->health_coid = -1;
        }
        return 0;
    }
    if (r.status != LC_GO) {
        *dead = (int)r.limit;           /* health_mon puts the dead id here */
        return 0;
    }
    return 1;
}

static void evaluate(const lc_data_t *d, lc_reply_t *r, void *ctx)
{
    gnd_ctx_t *c = ctx;
    r->status = LC_GO; r->reason = LC_R_NONE; r->measured = r->limit = 0.0f;

    if (d->gnd.link_margin_db < c->link_min_db)
        FAIL(LC_R_LINK_MARGIN, d->gnd.link_margin_db, c->link_min_db);
    if (d->gnd.frame_loss_pct > c->frame_loss_max)
        FAIL(LC_R_FRAME_LOSS, d->gnd.frame_loss_pct, c->frame_loss_max);
    if (d->gnd.stations_locked < c->stations_min)
        FAIL(LC_R_TRACKING, (float)d->gnd.stations_locked, (float)c->stations_min);
    if (!d->gnd.ground_power && !lc_in_flight(d->phase))
        FAIL(LC_R_GROUND_POWER, 0.0f, 1.0f);
    if (!d->gnd.ups_online)
        FAIL(LC_R_UPS, 0.0f, 1.0f);
    if (!d->gnd.recorder_running)
        FAIL(LC_R_RECORDER, 0.0f, 1.0f);

    if (c->require_health) {
        int dead;
        if (!health_ok(c, &dead))
            FAIL(LC_R_HEARTBEAT, (float)dead, 0.0f);   /* measured = dead process id */
    }
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static gnd_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[gnd_mon] %s not found, using built-in limits\n", cfg_path);
    c.link_min_db    = lc_cfg_float(cfg, "gnd.link_margin_min_db", 6.0f);
    c.frame_loss_max = lc_cfg_float(cfg, "gnd.frame_loss_max_pct", 0.1f);
    c.stations_min   = lc_cfg_int  (cfg, "gnd.stations_min", 2);
    c.require_health = lc_cfg_int  (cfg, "gnd.require_health_mon", 1);
    c.health_coid    = -1;
    lc_cfg_free(cfg);

    static const lc_monitor_def_t def = {
        .name = LC_NAME_GND_MON, .id = LC_ID_GND_MON, .scan_hz = 10,
        .evaluate = evaluate, .ctx = &c,
    };
    return lc_monitor_run(&def);
}
