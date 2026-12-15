/*
 * lc_range_mon.c - Go/No-Go monitor #3: range safety and airspace.
 *
 * Server name : lc_range_mon     Priority : 60 (highest)     Scan : 10 Hz
 *
 * Before liftoff (Go/No-Go):
 *   flight termination system (FTS) armed + self-test + battery + receiver
 *   margin, restricted airspace clear, maritime exclusion zone clear,
 *   enough range radars tracking.
 * In flight (abort authority):
 *   if the vehicle leaves the safety corridor, falls back while still low,
 *   or the FTS command link is lost, it sends an ABORT pulse to every
 *   subscriber (the flight director) immediately. Pulses never block.
 *
 * Usage: lc_range_mon [limits.cfg]
 */
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

typedef struct {
    float fts_batt_min, rx_margin_min;
    int   radars_min;
    float fall_vvel_mps, fall_alt_m;
    int   aborted;          /* send the abort pulse only once per flight */
} range_ctx_t;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

/* in-flight safety rules; returns reason or LC_R_NONE */
static int flight_violation(const range_ctx_t *c, const lc_data_t *d, float *meas)
{
    if (d->range.corridor_violation) { *meas = 1.0f; return LC_R_CORRIDOR; }
    if (d->range.fts_rx_margin_db < c->rx_margin_min) {
        *meas = d->range.fts_rx_margin_db; return LC_R_FTS_RX_MARGIN;
    }
    /* falling back while still low and before orbit: vehicle has failed */
    if (d->phase < LC_PH_SECO && d->veh.vvel_mps < c->fall_vvel_mps &&
        d->veh.alt_m < c->fall_alt_m) {
        *meas = (float)d->veh.vvel_mps; return LC_R_CORRIDOR;
    }
    return LC_R_NONE;
}

static void evaluate(const lc_data_t *d, lc_reply_t *r, void *ctx)
{
    const range_ctx_t *c = ctx;
    r->status = LC_GO; r->reason = LC_R_NONE; r->measured = r->limit = 0.0f;

    if (lc_in_flight(d->phase)) {
        float m = 0.0f;
        int why = flight_violation(c, d, &m);
        if (why != LC_R_NONE)
            FAIL(why, m, 0.0f);
        return;
    }

    if (!d->range.fts_armed)
        FAIL(LC_R_FTS_NOT_ARMED, 0.0f, 1.0f);
    if (!d->range.fts_selftest_ok)
        FAIL(LC_R_FTS_SELFTEST, 0.0f, 1.0f);
    if (d->range.fts_battery_pct < c->fts_batt_min)
        FAIL(LC_R_FTS_BATTERY, d->range.fts_battery_pct, c->fts_batt_min);
    if (d->range.fts_rx_margin_db < c->rx_margin_min)
        FAIL(LC_R_FTS_RX_MARGIN, d->range.fts_rx_margin_db, c->rx_margin_min);
    if (d->range.aircraft_in_zone > 0)
        FAIL(LC_R_AIRSPACE, (float)d->range.aircraft_in_zone, 0.0f);
    if (d->range.vessels_in_zone > 0)
        FAIL(LC_R_MARITIME, (float)d->range.vessels_in_zone, 0.0f);
    if (d->range.radars_tracking < c->radars_min)
        FAIL(LC_R_RADARS, (float)d->range.radars_tracking, (float)c->radars_min);
}

/* every scan: in flight, a violation triggers the ABORT pulse at once */
static void on_scan(lc_server_t *srv, const lc_data_t *d, void *ctx)
{
    range_ctx_t *c = ctx;

    if (!lc_in_flight(d->phase)) {
        c->aborted = 0;                 /* re-arm for the next flight */
        return;
    }
    if (c->aborted)
        return;

    float m = 0.0f;
    int why = flight_violation(c, d, &m);
    if (why != LC_R_NONE) {
        c->aborted = 1;
        printf("[range_mon] *** RANGE SAFETY ABORT: %s ***\n", lc_reason_str(why));
        fflush(stdout);
        lc_server_notify(srv, LC_PULSE_ABORT, lc_pack(LC_ID_RANGE_MON, why, 0));
    }
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static range_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[range_mon] %s not found, using built-in limits\n", cfg_path);
    c.fts_batt_min  = lc_cfg_float(cfg, "range.fts_battery_min_pct", 95.0f);
    c.rx_margin_min = lc_cfg_float(cfg, "range.fts_rx_margin_min_db", 12.0f);
    c.radars_min    = lc_cfg_int  (cfg, "range.radars_min", 2);
    c.fall_vvel_mps = lc_cfg_float(cfg, "range.fall_vvel_mps", -100.0f);
    c.fall_alt_m    = lc_cfg_float(cfg, "range.fall_alt_m", 60000.0f);
    lc_cfg_free(cfg);

    static const lc_monitor_def_t def = {
        .name = LC_NAME_RANGE_MON, .id = LC_ID_RANGE_MON, .scan_hz = 10,
        .evaluate = evaluate, .on_scan = on_scan, .ctx = &c,
    };
    return lc_monitor_run(&def);
}
