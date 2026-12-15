/*
 * lc_wx_mon.c - Go/No-Go monitor #1: weather and atmospheric conditions.
 *
 * Server name : lc_wx_mon        Priority : 30        Scan : 10 Hz
 *
 * Checks (illustrative launch commit criteria, limits in limits.cfg):
 *   surface peak wind, upper-level wind shear, lightning within 10 nmi in
 *   the last 30 min, cloud ceiling, anvil cloud nearby, precipitation,
 *   air temperature range.
 * Weather does not apply once the vehicle is flying -> N/A in flight.
 *
 * Usage: lc_wx_mon [limits.cfg]
 */
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

typedef struct {
    float wind_max_kt, shear_max, lightning_nmi, lightning_min;
    float ceiling_min_ft, temp_min_c, temp_max_c;
} wx_lim_t;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

static void evaluate(const lc_data_t *d, lc_reply_t *r, void *ctx)
{
    const wx_lim_t *L = ctx;
    r->status = LC_GO; r->reason = LC_R_NONE; r->measured = r->limit = 0.0f;

    if (lc_in_flight(d->phase)) { r->status = LC_NA; return; }

    if (d->wx.surface_wind_kt > L->wind_max_kt)
        FAIL(LC_R_WX_WIND, d->wx.surface_wind_kt, L->wind_max_kt);
    if (d->wx.shear_index > L->shear_max)
        FAIL(LC_R_WX_SHEAR, d->wx.shear_index, L->shear_max);
    if (d->wx.lightning_nmi <= L->lightning_nmi && d->wx.min_since_strike < L->lightning_min)
        FAIL(LC_R_WX_LIGHTNING, d->wx.lightning_nmi, L->lightning_nmi);
    if (d->wx.ceiling_ft < L->ceiling_min_ft)
        FAIL(LC_R_WX_CEILING, d->wx.ceiling_ft, L->ceiling_min_ft);
    if (d->wx.anvil_nearby)
        FAIL(LC_R_WX_ANVIL, 1.0f, 0.0f);
    if (d->wx.precip)
        FAIL(LC_R_WX_PRECIP, 1.0f, 0.0f);
    if (d->wx.air_temp_c < L->temp_min_c)
        FAIL(LC_R_WX_TEMP, d->wx.air_temp_c, L->temp_min_c);
    if (d->wx.air_temp_c > L->temp_max_c)
        FAIL(LC_R_WX_TEMP, d->wx.air_temp_c, L->temp_max_c);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static wx_lim_t L;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[wx_mon] %s not found, using built-in limits\n", cfg_path);
    L.wind_max_kt    = lc_cfg_float(cfg, "wx.surface_wind_max_kt", 30.0f);
    L.shear_max      = lc_cfg_float(cfg, "wx.shear_index_max", 1.0f);
    L.lightning_nmi  = lc_cfg_float(cfg, "wx.lightning_radius_nmi", 10.0f);
    L.lightning_min  = lc_cfg_float(cfg, "wx.lightning_wait_min", 30.0f);
    L.ceiling_min_ft = lc_cfg_float(cfg, "wx.ceiling_min_ft", 6000.0f);
    L.temp_min_c     = lc_cfg_float(cfg, "wx.air_temp_min_c", 2.0f);
    L.temp_max_c     = lc_cfg_float(cfg, "wx.air_temp_max_c", 35.0f);
    lc_cfg_free(cfg);

    static const lc_monitor_def_t def = {
        .name = LC_NAME_WX_MON, .id = LC_ID_WX_MON, .scan_hz = 10,
        .evaluate = evaluate, .ctx = &L,
    };
    return lc_monitor_run(&def);
}
