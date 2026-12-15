/*
 * guidance.h - Ascent guidance used by lc_gnc.
 *
 * Stage 1: vertical rise, then an open-loop pitch program: the pitch
 *          angle goes steadily from 90 deg to kick_pitch_deg.
 * Stage 2: closed-loop altitude/vertical-speed control: tilt just enough
 *          to hold the target altitude while the engine builds up
 *          horizontal speed. Cut-off when the perigee reaches the target.
 */
#ifndef GUIDANCE_H
#define GUIDANCE_H

#include "lc_common.h"

typedef struct {
    double kick_start_s, kick_end_s, kick_pitch_deg;   /* stage-1 pitch program */
    double target_alt_m;
    double k_alt;               /* 1/s : desired vertical speed per metre error */
    double k_vh;                /* 1/s : vertical acceleration per m/s error     */
    double vh_max_mps;
    double cutoff_perigee_km;
} gnc_params_t;

void   gnc_defaults(gnc_params_t *g);
void   gnc_load(gnc_params_t *g, const lc_cfg_t *cfg);

/* pitch command in degrees (90 = vertical) for the current state */
double gnc_pitch_cmd(const gnc_params_t *g, const lc_data_t *d, double last_cmd);

/* 1 when stage 2 should be shut down: orbit reached (perigee within
 * 10 km of the current altitude, or at cutoff_perigee_km) */
int    gnc_orbit_reached(const gnc_params_t *g, const lc_data_t *d);

/* 1 in the last 300 m/s before orbital speed (stage 2): throttle down */
int    gnc_terminal(const gnc_params_t *g, const lc_data_t *d);

#endif
