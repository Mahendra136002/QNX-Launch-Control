/*
 * lc_prop_mon.c - Go/No-Go monitor #2: propulsion, fuel and thermal.
 *
 * Server name : lc_prop_mon        Priority : 50
 *
 * - Answers LC_STATUS_QUERY from the flight director (GO / NO_GO + why).
 * - Scans the shared state at 50 Hz on its own timer pulse.
 * - Thermal zones use a persistence filter (N samples in a row before
 *   raising a level) and hysteresis (must cool below limit - H to clear).
 * - Any change GO -> NO_GO is pushed to subscribers immediately with a
 *   REDLINE pulse; temperature level rises with a TEMP_ALERT pulse.
 *
 * Usage: lc_prop_mon [limits.cfg]
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

#define SCAN_HZ        50
#define HEARTBEAT_MS   100

typedef struct {
    int   reason;
    float warn, caution, crit;
    int   level;        /* lc_temp_level_t (filtered) */
    int   over;         /* consecutive samples above current level */
} zone_t;

typedef struct {
    lc_server_t *srv;
    lc_state_t  *st;

    /* limits (from limits.cfg or built-in defaults) */
    float load_tol_pct;
    float fuel_sp_kpa, lox_sp_kpa, tank_tol_pct;
    float lox_tmin_c, lox_tmax_c;
    float hyst_c;
    int   persist;

    zone_t zones[LC_ZONE_COUNT];

    /* last overall result, to detect changes */
    int last_status, last_reason;
    unsigned long scans;
} prop_ctx_t;

/* ------------------------------------------------------------------ */

static void load_limits(prop_ctx_t *c, const lc_cfg_t *cfg)
{
    c->load_tol_pct = lc_cfg_float(cfg, "prop.load_tol_pct", 0.5f);
    c->fuel_sp_kpa  = lc_cfg_float(cfg, "prop.fuel_tank_setpoint_kpa", 350.0f);
    c->lox_sp_kpa   = lc_cfg_float(cfg, "prop.lox_tank_setpoint_kpa", 350.0f);
    c->tank_tol_pct = lc_cfg_float(cfg, "prop.tank_tol_pct", 3.0f);
    c->lox_tmin_c   = lc_cfg_float(cfg, "prop.lox_temp_min_c", -200.0f);
    c->lox_tmax_c   = lc_cfg_float(cfg, "prop.lox_temp_max_c", -190.0f);
    c->hyst_c       = lc_cfg_float(cfg, "thermal.hysteresis_c", 5.0f);
    c->persist      = lc_cfg_int  (cfg, "thermal.persist_samples", 3);

    static const struct { const char *key; int reason; float w, ca, cr; } z[LC_ZONE_COUNT] = {
        [LC_ZONE_ENGINE]    = { "engine",    LC_R_TEMP_ENGINE,    900, 1000, 1100 },
        [LC_ZONE_TURBOPUMP] = { "turbopump", LC_R_TEMP_TURBOPUMP, 600,  700,  800 },
        [LC_ZONE_AVIONICS]  = { "avionics",  LC_R_TEMP_AVIONICS,   70,   78,   85 },
        [LC_ZONE_BATTERY]   = { "battery",   LC_R_TEMP_BATTERY,    50,   55,   60 },
    };
    char key[64];
    for (int i = 0; i < LC_ZONE_COUNT; i++) {
        c->zones[i].reason = z[i].reason;
        snprintf(key, sizeof key, "thermal.%s.warn_c", z[i].key);
        c->zones[i].warn = lc_cfg_float(cfg, key, z[i].w);
        snprintf(key, sizeof key, "thermal.%s.caution_c", z[i].key);
        c->zones[i].caution = lc_cfg_float(cfg, key, z[i].ca);
        snprintf(key, sizeof key, "thermal.%s.crit_c", z[i].key);
        c->zones[i].crit = lc_cfg_float(cfg, key, z[i].cr);
        c->zones[i].level = LC_TL_NORMAL;
        c->zones[i].over  = 0;
    }
}

/* ---------------------------- thermal ------------------------------ */

static float zone_threshold(const zone_t *z, int level)
{
    switch (level) {
    case LC_TL_WARNING:  return z->warn;
    case LC_TL_CAUTION:  return z->caution;
    case LC_TL_CRITICAL: return z->crit;
    default:             return -1e9f;
    }
}

static int raw_level(const zone_t *z, float t)
{
    if (t >= z->crit)    return LC_TL_CRITICAL;
    if (t >= z->caution) return LC_TL_CAUTION;
    if (t >= z->warn)    return LC_TL_WARNING;
    return LC_TL_NORMAL;
}

/* returns +1 if level rose, -1 if it fell, 0 if unchanged */
static int update_zone(prop_ctx_t *c, zone_t *z, float t)
{
    int raw = raw_level(z, t);

    if (raw > z->level) {
        /* persistence: N consecutive samples above before we believe it */
        if (++z->over >= c->persist) {
            z->level = raw;
            z->over  = 0;
            return +1;
        }
        return 0;
    }

    z->over = 0;
    /* hysteresis: drop a level only when clearly below its threshold */
    int changed = 0;
    while (z->level > LC_TL_NORMAL && t < zone_threshold(z, z->level) - c->hyst_c) {
        z->level--;
        changed = -1;
    }
    return changed;
}

/* --------------------------- Go/No-Go ------------------------------ */

/* fills r with the FIRST failing check, in a fixed order */
static void evaluate(const prop_ctx_t *c, const lc_data_t *d, lc_reply_t *r)
{
    r->status = LC_GO;
    r->reason = LC_R_NONE;
    r->measured = 0.0f;
    r->limit = 0.0f;

#define FAIL(rsn, meas, lim) do { r->status = LC_NO_GO; r->reason = (rsn); \
                                  r->measured = (meas); r->limit = (lim); return; } while (0)

    /* loading, pressurisation and chill-down only matter on the pad;
     * in flight only the thermal zones are checked */
    if (lc_in_flight(d->phase))
        goto thermal;

    if (fabsf(d->prop.fuel_load_pct - 100.0f) > c->load_tol_pct)
        FAIL(LC_R_FUEL_LOAD, d->prop.fuel_load_pct, c->load_tol_pct);

    if (fabsf(d->prop.lox_load_pct - 100.0f) > c->load_tol_pct)
        FAIL(LC_R_LOX_LOAD, d->prop.lox_load_pct, c->load_tol_pct);

    if (fabsf(d->prop.fuel_tank_kpa - c->fuel_sp_kpa) / c->fuel_sp_kpa * 100.0f > c->tank_tol_pct)
        FAIL(LC_R_FUEL_TANK_PRESS, d->prop.fuel_tank_kpa, c->fuel_sp_kpa);

    if (fabsf(d->prop.lox_tank_kpa - c->lox_sp_kpa) / c->lox_sp_kpa * 100.0f > c->tank_tol_pct)
        FAIL(LC_R_LOX_TANK_PRESS, d->prop.lox_tank_kpa, c->lox_sp_kpa);

    if (d->prop.lox_temp_c < c->lox_tmin_c)
        FAIL(LC_R_LOX_TEMP, d->prop.lox_temp_c, c->lox_tmin_c);
    if (d->prop.lox_temp_c > c->lox_tmax_c)
        FAIL(LC_R_LOX_TEMP, d->prop.lox_temp_c, c->lox_tmax_c);

    if (!d->prop.chilldown_done)
        FAIL(LC_R_CHILLDOWN, 0.0f, 1.0f);

    if (!d->prop.tvc_selftest_ok)
        FAIL(LC_R_TVC, 0.0f, 1.0f);

thermal:
    /* thermal: WARNING is still GO; CAUTION or CRITICAL is NO_GO */
    for (int i = 0; i < LC_ZONE_COUNT; i++) {
        const zone_t *z = &c->zones[i];
        if (z->level >= LC_TL_CAUTION)
            FAIL(z->reason, d->temp_c[i], zone_threshold(z, z->level));
    }
#undef FAIL
}

/* ----------------------------- handlers ---------------------------- */

static void scan(prop_ctx_t *c)
{
    lc_data_t d;
    lc_state_snapshot(c->st, &d);
    c->scans++;
    lc_heartbeat_ensure(LC_ID_PROP_MON, HEARTBEAT_MS);

    /* thermal zones */
    for (int i = 0; i < LC_ZONE_COUNT; i++) {
        zone_t *z = &c->zones[i];
        int change = update_zone(c, z, d.temp_c[i]);
        if (change != 0) {
            printf("[prop_mon] %s temperature %s (%.1f C)\n",
                   lc_zone_str(i), lc_temp_level_str(z->level), d.temp_c[i]);
            lc_server_notify(c->srv, LC_PULSE_TEMP_ALERT,
                             lc_pack(i, z->level, (int)lrintf(d.temp_c[i])));
        }
    }

    /* overall result: push changes to subscribers right away */
    lc_reply_t r;
    evaluate(c, &d, &r);
    if (r.status != c->last_status || r.reason != c->last_reason) {
        if (r.status == LC_NO_GO) {
            printf("[prop_mon] REDLINE: %s (measured %.2f, limit %.2f)\n",
                   lc_reason_str(r.reason), r.measured, r.limit);
            lc_server_notify(c->srv, LC_PULSE_REDLINE,
                             lc_pack(LC_ID_PROP_MON, r.reason, (int)lrintf(r.measured * 10.0f)));
        } else {
            printf("[prop_mon] back to GO\n");
            lc_server_notify(c->srv, LC_PULSE_CLEAR, lc_pack(LC_ID_PROP_MON, 0, 0));
        }
        c->last_status = r.status;
        c->last_reason = r.reason;
    }
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv;
    if (p->code == LC_PULSE_TICK)
        scan((prop_ctx_t *)ctx);
}

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    prop_ctx_t *c = ctx;
    lc_reply_t r = { .status = LC_ERR };

    switch (req->type) {
    case LC_STATUS_QUERY: {
        lc_data_t d;
        lc_state_snapshot(c->st, &d);   /* fresh data, not the last scan */
        evaluate(c, &d, &r);
        break;
    }
    default:
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply(rcvid, &r);
}

/* ------------------------------- main ------------------------------ */

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static prop_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[prop_mon] %s not found, using built-in limits\n", cfg_path);
    load_limits(&c, cfg);
    lc_cfg_free(cfg);

    /* create the shared state if sensor_sim is not running yet */
    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    c.srv = lc_server_create(LC_NAME_PROP_MON);
    if (c.srv == NULL)
        return EXIT_FAILURE;

    c.last_status = LC_GO;
    c.last_reason = LC_R_NONE;

    if (lc_timer_pulse(lc_server_self_coid(c.srv), LC_PULSE_TICK, 0,
                       1000 / SCAN_HZ, NULL) == -1)
        return EXIT_FAILURE;

    printf("[prop_mon] ready: name '%s', scanning at %d Hz\n", LC_NAME_PROP_MON, SCAN_HZ);
    fflush(stdout);

    lc_server_run(c.srv, on_msg, on_pulse, &c);

    lc_server_destroy(c.srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
