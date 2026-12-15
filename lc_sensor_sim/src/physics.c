/*
 * physics.c - Simplified 2D rocket physics (see physics.h).
 * Pure functions on lc_data_t: no QNX calls, so it can be unit-tested
 * on any PC.
 */
#include <math.h>

#include "physics.h"

void phys_defaults(phys_params_t *p)
{
    /* illustrative two-stage medium launcher */
    p->s1_dry_kg   = 25000.0;  p->s1_prop_kg = 400000.0;
    p->s1_thrust_n = 7.6e6;    p->s1_isp_s   = 290.0;
    p->s2_dry_kg   = 4000.0;   p->s2_prop_kg = 110000.0;
    p->s2_thrust_n = 9.8e5;    p->s2_isp_s   = 345.0;
    p->fairing_kg  = 1900.0;   p->payload_kg = 5000.0;
    p->cda_m2      = 3.2;
    p->engine_tau_s   = 0.5;
    p->temp_tau_s     = 20.0;
    p->pitch_rate_dps = 3.0;
}

void phys_load(phys_params_t *p, const lc_cfg_t *c)
{
    phys_defaults(p);
    p->s1_dry_kg   = lc_cfg_float(c, "sim.s1_dry_kg",   (float)p->s1_dry_kg);
    p->s1_prop_kg  = lc_cfg_float(c, "sim.s1_prop_kg",  (float)p->s1_prop_kg);
    p->s1_thrust_n = lc_cfg_float(c, "sim.s1_thrust_n", (float)p->s1_thrust_n);
    p->s1_isp_s    = lc_cfg_float(c, "sim.s1_isp_s",    (float)p->s1_isp_s);
    p->s2_dry_kg   = lc_cfg_float(c, "sim.s2_dry_kg",   (float)p->s2_dry_kg);
    p->s2_prop_kg  = lc_cfg_float(c, "sim.s2_prop_kg",  (float)p->s2_prop_kg);
    p->s2_thrust_n = lc_cfg_float(c, "sim.s2_thrust_n", (float)p->s2_thrust_n);
    p->s2_isp_s    = lc_cfg_float(c, "sim.s2_isp_s",    (float)p->s2_isp_s);
    p->fairing_kg  = lc_cfg_float(c, "sim.fairing_kg",  (float)p->fairing_kg);
    p->payload_kg  = lc_cfg_float(c, "sim.payload_kg",  (float)p->payload_kg);
    p->cda_m2      = lc_cfg_float(c, "sim.cda_m2",      (float)p->cda_m2);
}

double phys_mass(const phys_params_t *p, const lc_data_t *d)
{
    double m = p->s2_dry_kg + d->veh.prop2_kg;
    if (d->veh.stage == 1)
        m += p->s1_dry_kg + d->veh.prop1_kg;
    if (d->veh.fairing_attached)
        m += p->fairing_kg;
    if (d->veh.payload_attached)
        m += p->payload_kg;
    return m;
}

/* average chamber pressure of the engines of the current stage, 0..1 */
static double engine_level(const lc_data_t *d)
{
    if (d->veh.stage == 1) {
        double s = 0.0;
        for (int i = 0; i < LC_NUM_ENGINES; i++)
            s += d->prop.chamber_press_pct[i];
        return s / (LC_NUM_ENGINES * 100.0);
    }
    return d->prop.chamber_press_pct[0] / 100.0;    /* stage 2: one engine */
}

double phys_thrust(const phys_params_t *p, const lc_data_t *d, double *mdot)
{
    double lvl = engine_level(d);
    double thrust = 0.0, isp = 1.0;

    if (d->veh.stage == 1 && d->veh.prop1_kg > 0.0) {
        thrust = p->s1_thrust_n * lvl;  isp = p->s1_isp_s;
    } else if (d->veh.stage == 2 && d->veh.prop2_kg > 0.0) {
        thrust = p->s2_thrust_n * lvl;  isp = p->s2_isp_s;
    }
    if (mdot != NULL)
        *mdot = thrust / (isp * PHYS_G0);
    return thrust;
}

void phys_step_engines(const phys_params_t *p, lc_data_t *d, double dt)
{
    if (dt <= 0.0)
        return;

    /* chamber pressure follows the throttle with a first-order lag */
    double k = 1.0 - exp(-dt / p->engine_tau_s);
    for (int i = 0; i < LC_NUM_ENGINES; i++) {
        double target = 0.0;
        int used = (d->veh.stage == 1) || (i == 0);
        int has_prop = (d->veh.stage == 1) ? d->veh.prop1_kg > 0.0 : d->veh.prop2_kg > 0.0;
        if (d->prop.engines_running && used && has_prop) {
            target = d->prop.throttle_pct;
            /* injected fault: a weak engine that never gets above 60 % */
            if (d->veh.stage == 1 && d->prop.engine_fault == i + 1 && target > 60.0)
                target = 60.0;
        }
        d->prop.chamber_press_pct[i] += (float)((target - d->prop.chamber_press_pct[i]) * k);
    }

    /* engine and turbopump temperatures follow the engine load
     * (only while burning or flying; on the pad they stay as they are,
     *  so an injected overheat persists until someone fixes it) */
    if (d->prop.engines_running || lc_in_flight(d->phase)) {
        double load = engine_level(d);
        double kt = 1.0 - exp(-dt / p->temp_tau_s);
        double eq_engine = 25.0 + 800.0 * load;
        double eq_pump   = 25.0 + 500.0 * load;
        d->temp_c[LC_ZONE_ENGINE]    += (float)((eq_engine - d->temp_c[LC_ZONE_ENGINE]) * kt);
        d->temp_c[LC_ZONE_TURBOPUMP] += (float)((eq_pump   - d->temp_c[LC_ZONE_TURBOPUMP]) * kt);
    }
}

void phys_step_flight(const phys_params_t *p, lc_data_t *d, double dt)
{
    double h  = d->veh.alt_m;
    double vx = d->veh.hvel_mps, vh = d->veh.vvel_mps;
    double r  = PHYS_R_EARTH + h;
    double m  = phys_mass(p, d);

    double mdot = 0.0;
    double thrust = phys_thrust(p, d, &mdot);

    /* burn propellant */
    if (thrust > 0.0) {
        if (d->veh.stage == 1) {
            d->veh.prop1_kg -= (float)(mdot * dt);
            if (d->veh.prop1_kg < 0.0f) d->veh.prop1_kg = 0.0f;
        } else {
            d->veh.prop2_kg -= (float)(mdot * dt);
            if (d->veh.prop2_kg < 0.0f) d->veh.prop2_kg = 0.0f;
        }
    }

    /* attitude follows the GNC command at a limited rate */
    double dp = d->veh.pitch_cmd_deg - d->veh.pitch_deg;
    double maxstep = p->pitch_rate_dps * dt;
    if (dp >  maxstep) dp =  maxstep;
    if (dp < -maxstep) dp = -maxstep;
    d->veh.pitch_deg += (float)dp;

    /* forces */
    double rho = (h < 150000.0) ? 1.225 * exp(-h / 8500.0) : 0.0;
    double v   = sqrt(vx * vx + vh * vh);
    double q   = 0.5 * rho * v * v;
    double drag = q * p->cda_m2;
    double pr  = d->veh.pitch_deg * M_PI / 180.0;

    double tx = thrust / m * cos(pr), th = thrust / m * sin(pr);
    double dx = 0.0, dh = 0.0;
    if (v > 1.0) { dx = drag / m * vx / v; dh = drag / m * vh / v; }

    double ax = tx - dx;
    double ah = th - dh - PHYS_MU / (r * r) + vx * vx / r;

    vx += ax * dt;
    vh += ah * dt;
    d->veh.downrange_m += vx * dt * PHYS_R_EARTH / r;
    h += vh * dt;
    if (h < 0.0) { h = 0.0; if (vh < 0.0) vh = 0.0; }

    d->veh.alt_m      = h;
    d->veh.hvel_mps   = vx;
    d->veh.vvel_mps   = vh;
    d->veh.vel_mps    = sqrt(vx * vx + vh * vh);
    d->veh.q_pa       = q;
    d->veh.mass_kg    = phys_mass(p, d);
    d->veh.accel_mps2 = sqrt((tx - dx) * (tx - dx) + (th - dh) * (th - dh));
}

void phys_orbit(lc_data_t *d)
{
    double r  = PHYS_R_EARTH + d->veh.alt_m;
    double vx = d->veh.hvel_mps, vh = d->veh.vvel_mps;
    double v2 = vx * vx + vh * vh;
    double eps = v2 / 2.0 - PHYS_MU / r;            /* specific energy        */
    double hm  = r * vx;                            /* specific ang. momentum */

    if (eps >= 0.0) {                               /* escape trajectory */
        d->veh.apogee_km  = 99999.0;
        d->veh.perigee_km = (hm * hm / PHYS_MU / 2.0 - PHYS_R_EARTH) / 1000.0;
        return;
    }
    double a = -PHYS_MU / (2.0 * eps);
    double e2 = 1.0 + 2.0 * eps * hm * hm / (PHYS_MU * PHYS_MU);
    double e = (e2 > 0.0) ? sqrt(e2) : 0.0;
    d->veh.apogee_km  = (a * (1.0 + e) - PHYS_R_EARTH) / 1000.0;
    d->veh.perigee_km = (a * (1.0 - e) - PHYS_R_EARTH) / 1000.0;
}
