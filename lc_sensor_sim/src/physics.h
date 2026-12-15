/*
 * physics.h - Simplified 2D rocket physics used by sensor_sim.
 *
 * Flat 2D model over a round Earth: altitude + downrange, gravity that
 * falls off with altitude, exponential atmosphere, drag, two stages,
 * first-order engine spool-up, and a centrifugal term so a fast enough
 * horizontal velocity becomes an orbit. Numbers are illustrative.
 */
#ifndef PHYSICS_H
#define PHYSICS_H

#include "lc_common.h"

#define PHYS_R_EARTH   6371000.0      /* m        */
#define PHYS_MU        3.986004e14    /* m^3/s^2  */
#define PHYS_G0        9.80665        /* m/s^2    */

typedef struct {
    double s1_dry_kg, s1_prop_kg, s1_thrust_n, s1_isp_s;
    double s2_dry_kg, s2_prop_kg, s2_thrust_n, s2_isp_s;
    double fairing_kg, payload_kg;
    double cda_m2;                  /* drag coefficient x area              */
    double engine_tau_s;            /* chamber pressure spool time constant */
    double temp_tau_s;              /* engine / turbopump thermal lag        */
    double pitch_rate_dps;          /* max attitude change rate              */
} phys_params_t;

void   phys_defaults(phys_params_t *p);
void   phys_load(phys_params_t *p, const lc_cfg_t *cfg);
double phys_mass(const phys_params_t *p, const lc_data_t *d);

/* engines: chamber pressure spool + engine/turbopump temperatures */
void   phys_step_engines(const phys_params_t *p, lc_data_t *d, double dt);

/* vehicle motion + propellant burn (only after liftoff) */
void   phys_step_flight(const phys_params_t *p, lc_data_t *d, double dt);

/* apogee / perigee of the current trajectory */
void   phys_orbit(lc_data_t *d);

/* current thrust in newtons (0 if engines off or no propellant) */
double phys_thrust(const phys_params_t *p, const lc_data_t *d, double *mdot);

#endif
