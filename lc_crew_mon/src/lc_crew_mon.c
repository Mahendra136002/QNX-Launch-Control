/*
 * lc_crew_mon.c - Go/No-Go monitor #6: crew systems.
 *
 * Server name : lc_crew_mon      Priority : 55        Scan : 10 Hz
 *
 * Checks: cabin pressure, O2 concentration, CO2, hatch sealed, crew
 * access arm retracted, launch abort system (LAS) armed, crew comm check.
 * For an uncrewed (satellite) mission it answers N/A, so the same software
 * runs both mission profiles (crew.crewed in the shared state / injector).
 *
 * Usage: lc_crew_mon [limits.cfg]
 */
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

typedef struct {
    float cabin_min_kpa, cabin_max_kpa, o2_min, o2_max, co2_max;
} crew_ctx_t;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

static void evaluate(const lc_data_t *d, lc_reply_t *r, void *ctx)
{
    const crew_ctx_t *c = ctx;
    r->status = LC_GO; r->reason = LC_R_NONE; r->measured = r->limit = 0.0f;

    if (!d->crew.crewed) { r->status = LC_NA; return; }

    if (d->crew.cabin_kpa < c->cabin_min_kpa)
        FAIL(LC_R_CABIN_PRESS, d->crew.cabin_kpa, c->cabin_min_kpa);
    if (d->crew.cabin_kpa > c->cabin_max_kpa)
        FAIL(LC_R_CABIN_PRESS, d->crew.cabin_kpa, c->cabin_max_kpa);
    if (d->crew.o2_pct < c->o2_min)
        FAIL(LC_R_O2, d->crew.o2_pct, c->o2_min);
    if (d->crew.o2_pct > c->o2_max)
        FAIL(LC_R_O2, d->crew.o2_pct, c->o2_max);
    if (d->crew.co2_pct > c->co2_max)
        FAIL(LC_R_CO2, d->crew.co2_pct, c->co2_max);

    /* pad-only items: once flying these are fixed */
    if (!lc_in_flight(d->phase)) {
        if (!d->crew.hatch_sealed)
            FAIL(LC_R_HATCH, 0.0f, 1.0f);
        if (!d->crew.access_arm_retracted && d->mission_time_s > -2700.0)
            FAIL(LC_R_ACCESS_ARM, 0.0f, 1.0f);
        if (!d->crew.las_armed)
            FAIL(LC_R_LAS, 0.0f, 1.0f);
        if (!d->crew.comm_ok)
            FAIL(LC_R_CREW_COMM, 0.0f, 1.0f);
    }
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static crew_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[crew_mon] %s not found, using built-in limits\n", cfg_path);
    c.cabin_min_kpa = lc_cfg_float(cfg, "crew.cabin_min_kpa", 98.0f);
    c.cabin_max_kpa = lc_cfg_float(cfg, "crew.cabin_max_kpa", 104.0f);
    c.o2_min        = lc_cfg_float(cfg, "crew.o2_min_pct", 19.5f);
    c.o2_max        = lc_cfg_float(cfg, "crew.o2_max_pct", 23.5f);
    c.co2_max       = lc_cfg_float(cfg, "crew.co2_max_pct", 0.5f);
    lc_cfg_free(cfg);

    static const lc_monitor_def_t def = {
        .name = LC_NAME_CREW_MON, .id = LC_ID_CREW_MON, .scan_hz = 10,
        .evaluate = evaluate, .ctx = &c,
    };
    return lc_monitor_run(&def);
}
