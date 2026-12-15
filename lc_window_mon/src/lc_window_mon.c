/*
 * lc_window_mon.c - Go/No-Go monitor #5: orbital mechanics and launch window.
 *
 * Server name : lc_window_mon    Priority : 45        Scan : 10 Hz
 *
 * The launch window is given relative to the PLANNED T-0. Every hold
 * pushes the actual T-0 later (the director keeps that in win.slip_s).
 * If the holds push T-0 past the window close, this monitor goes NO-GO:
 * "window closed - recycle to tomorrow".
 *
 * Also checks: guidance target CRC, predicted insertion errors (apogee,
 * inclination) and collision-avoidance (COLA) blackout periods.
 * Not applicable in flight.
 *
 * Usage: lc_window_mon [limits.cfg]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

typedef struct {
    float apogee_err_max_km, incl_err_max_deg;
} win_ctx_t;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

static void evaluate(const lc_data_t *d, lc_reply_t *r, void *ctx)
{
    const win_ctx_t *c = ctx;
    r->status = LC_GO; r->reason = LC_R_NONE; r->measured = r->limit = 0.0f;

    if (lc_in_flight(d->phase)) { r->status = LC_NA; return; }

    if (d->win.slip_s > d->win.window_close_s)
        FAIL(LC_R_OUTSIDE_WINDOW, (float)d->win.slip_s, (float)d->win.window_close_s);
    if (d->win.slip_s < d->win.window_open_s)
        FAIL(LC_R_OUTSIDE_WINDOW, (float)d->win.slip_s, (float)d->win.window_open_s);
    if (!d->win.targets_crc_ok)
        FAIL(LC_R_TARGET_CRC, 0.0f, 1.0f);
    if (fabsf(d->win.pred_apogee_err_km) > c->apogee_err_max_km)
        FAIL(LC_R_INSERTION_APOGEE, d->win.pred_apogee_err_km, c->apogee_err_max_km);
    if (fabsf(d->win.pred_incl_err_deg) > c->incl_err_max_deg)
        FAIL(LC_R_INSERTION_INCL, d->win.pred_incl_err_deg, c->incl_err_max_deg);
    if (d->win.in_cola_blackout)
        FAIL(LC_R_COLA_BLACKOUT, 1.0f, 0.0f);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static win_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[window_mon] %s not found, using built-in limits\n", cfg_path);
    c.apogee_err_max_km = lc_cfg_float(cfg, "window.apogee_err_max_km", 5.0f);
    c.incl_err_max_deg  = lc_cfg_float(cfg, "window.incl_err_max_deg", 0.05f);
    lc_cfg_free(cfg);

    static const lc_monitor_def_t def = {
        .name = LC_NAME_WINDOW_MON, .id = LC_ID_WINDOW_MON, .scan_hz = 10,
        .evaluate = evaluate, .ctx = &c,
    };
    return lc_monitor_run(&def);
}
