/*
 * guidance.c - Ascent guidance (see guidance.h).
 * Pure functions on lc_data_t: no QNX calls, so it can be unit-tested.
 */
#include <math.h>

#include "guidance.h"

#define R_EARTH 6371000.0
#define MU      3.986004e14
#define DEG     (180.0 / M_PI)

void gnc_defaults(gnc_params_t *g)
{
    g->kick_start_s      = 10.0;    /* start of pitch program            */
    g->kick_end_s        = 160.0;   /* end of pitch program (about MECO) */
    g->kick_pitch_deg    = 30.0;    /* pitch at the end of the program   */
    g->target_alt_m      = 200000.0;
    g->k_alt             = 0.004;
    g->k_vh              = 0.05;
    g->vh_max_mps        = 250.0;
    g->cutoff_perigee_km = 180.0;
}

void gnc_load(gnc_params_t *g, const lc_cfg_t *c)
{
    gnc_defaults(g);
    g->kick_start_s      = lc_cfg_float(c, "gnc.kick_start_s",      (float)g->kick_start_s);
    g->kick_end_s        = lc_cfg_float(c, "gnc.kick_end_s",        (float)g->kick_end_s);
    g->kick_pitch_deg    = lc_cfg_float(c, "gnc.kick_pitch_deg",    (float)g->kick_pitch_deg);
    g->target_alt_m      = lc_cfg_float(c, "gnc.target_alt_km",     (float)(g->target_alt_m / 1000.0)) * 1000.0;
    g->cutoff_perigee_km = lc_cfg_float(c, "gnc.cutoff_perigee_km", (float)g->cutoff_perigee_km);
}

static double clamp(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

double gnc_pitch_cmd(const gnc_params_t *g, const lc_data_t *d, double last_cmd)
{
    double t = d->mission_time_s;

    if (!lc_in_flight(d->phase))
        return 90.0;

    if (d->veh.stage == 1) {
        /* open-loop pitch program: vertical rise, then a steady
         * pitch-over from 90 deg to kick_pitch_deg */
        if (t < g->kick_start_s)
            return 90.0;
        double f = clamp((t - g->kick_start_s) / (g->kick_end_s - g->kick_start_s), 0.0, 1.0);
        return 90.0 + f * (g->kick_pitch_deg - 90.0);
    }

    /* stage 2 */
    double a_thr = d->veh.accel_mps2;               /* sensed acceleration */
    if (!d->prop.engines_running || a_thr < 1.0)
        return last_cmd;                            /* coasting: hold attitude */

    double r = R_EARTH + d->veh.alt_m;
    double vx = d->veh.hvel_mps, vh = d->veh.vvel_mps;
    double vh_des = clamp(g->k_alt * (g->target_alt_m - d->veh.alt_m),
                          -g->vh_max_mps, g->vh_max_mps);
    /* in the last 1000 m/s before orbital speed, level off: climb rate -> 0,
     * so the orbit comes out nearly circular instead of elliptical */
    double v_circ = sqrt(MU / r);
    vh_des *= clamp((v_circ - vx) / 1000.0, 0.0, 1.0);
    double a_vert = MU / (r * r) - vx * vx / r + g->k_vh * (vh_des - vh);
    double s = clamp(a_vert / a_thr, -0.5, 0.95);
    return asin(s) * DEG;
}

/* cut off as soon as the orbit is (nearly) circular at the current height:
 * perigee within 10 km of the current altitude, or at the configured
 * target - whichever comes first. Waiting longer only raises the apogee. */
int gnc_orbit_reached(const gnc_params_t *g, const lc_data_t *d)
{
    if (d->veh.stage != 2 || !d->prop.engines_running)
        return 0;
    double alt_km = d->veh.alt_m / 1000.0;
    double need = alt_km - 10.0;
    if (need > g->cutoff_perigee_km)
        need = g->cutoff_perigee_km;
    return d->veh.perigee_km >= need;
}

/* terminal phase: within 300 m/s of orbital speed on stage 2.
 * gnc throttles down here so cutoff is precise (less tail-off, lower g). */
int gnc_terminal(const gnc_params_t *g, const lc_data_t *d)
{
    (void)g;
    if (d->veh.stage != 2 || !d->prop.engines_running)
        return 0;
    double r = R_EARTH + d->veh.alt_m;
    return sqrt(MU / r) - d->veh.hvel_mps < 300.0;
}
