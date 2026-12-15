/*
 * lc_sensor_sim.c - Simulated sensors and vehicle physics.
 *
 * Server name : lc_sensor_sim    Priority : 50        Tick : 50 Hz
 *
 * - Creates the shared state (start it right after health_mon).
 * - On the pad the flight director owns the clock; sensor_sim only spools
 *   the engines (chamber pressure, temperatures) using that clock.
 * - From LIFTOFF on, sensor_sim owns the clock: every 20 ms of real time it
 *   advances the physics by 20 ms x sim.flight_time_scale and writes the
 *   new mission time, position, velocity, mass, dynamic pressure and orbit.
 * - When a new count starts it puts the vehicle back on the pad.
 *
 * Usage: lc_sensor_sim [limits.cfg]
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"
#include "physics.h"

#define TICK_MS       20
#define SUBSTEP_S     0.02
#define HEARTBEAT_MS  100

typedef struct {
    lc_state_t   *st;
    phys_params_t P;
    double        scale;        /* flight time scale */
    double        last_t;
    int           last_phase;
} sim_ctx_t;

static void reset_vehicle(sim_ctx_t *c, lc_data_t *d)
{
    d->veh.alt_m = d->veh.downrange_m = 0.0;
    d->veh.hvel_mps = d->veh.vvel_mps = d->veh.vel_mps = d->veh.accel_mps2 = 0.0;
    d->veh.q_pa = 0.0;
    d->veh.apogee_km = d->veh.perigee_km = 0.0;
    d->veh.pitch_deg = d->veh.pitch_cmd_deg = 90.0f;
    d->veh.prop1_kg = (float)c->P.s1_prop_kg;
    d->veh.prop2_kg = (float)c->P.s2_prop_kg;
    d->veh.stage = 1;
    d->veh.fairing_attached = 1;
    d->veh.payload_attached = 1;
    d->veh.mass_kg = phys_mass(&c->P, d);
    for (int i = 0; i < LC_NUM_ENGINES; i++)
        d->prop.chamber_press_pct[i] = 0.0f;
    d->temp_c[LC_ZONE_ENGINE]    = 25.0f;
    d->temp_c[LC_ZONE_TURBOPUMP] = 25.0f;
    printf("[sensor_sim] vehicle reset on the pad (%.0f t)\n", d->veh.mass_kg / 1000.0);
    fflush(stdout);
}

static void tick(sim_ctx_t *c)
{
    lc_state_lock(c->st);
    lc_data_t *d = &c->st->d;
    int ph = d->phase;

    /* a new count is starting from a finished/aborted attempt: back to the pad */
    if (ph == LC_PH_TERMINAL_COUNT && c->last_phase != LC_PH_HOLD &&
        c->last_phase != LC_PH_TERMINAL_COUNT &&
        (d->veh.stage != 1 || d->veh.alt_m > 0.0 || !d->veh.fairing_attached ||
         d->veh.prop1_kg < c->P.s1_prop_kg))
        reset_vehicle(c, d);

    if (lc_in_flight(ph)) {
        /* we own the clock in flight */
        double dt = TICK_MS / 1000.0 * c->scale;
        int n = (int)ceil(dt / SUBSTEP_S);
        double h = dt / n;
        for (int i = 0; i < n; i++) {
            phys_step_engines(&c->P, d, h);
            phys_step_flight(&c->P, d, h);
        }
        phys_orbit(d);
        d->mission_time_s += dt;
    } else if (ph == LC_PH_ABORT) {
        /* engines wind down, vehicle frozen */
        phys_step_engines(&c->P, d, TICK_MS / 1000.0 * c->scale);
    } else {
        /* on the pad: follow the director's countdown clock */
        double dt = d->mission_time_s - c->last_t;
        if (dt > 0.0 && dt < 30.0)
            phys_step_engines(&c->P, d, dt);
        d->veh.mass_kg = phys_mass(&c->P, d);
    }

    c->last_t = d->mission_time_s;
    c->last_phase = ph;
    d->update_seq++;
    lc_state_unlock(c->st);

    lc_heartbeat_ensure(LC_ID_SENSOR_SIM, HEARTBEAT_MS);
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv;
    if (p->code == LC_PULSE_TICK)
        tick((sim_ctx_t *)ctx);
}

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv; (void)ctx;
    if (req->type != LC_STATUS_QUERY) {
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply_t r = { .status = LC_GO };
    lc_reply(rcvid, &r);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static sim_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[sensor_sim] %s not found, using built-in values\n", cfg_path);
    phys_load(&c.P, cfg);
    c.scale = lc_cfg_float(cfg, "sim.flight_time_scale", 5.0f);
    lc_cfg_free(cfg);

    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    lc_state_lock(c.st);
    c.last_t = c.st->d.mission_time_s;
    c.last_phase = c.st->d.phase;
    if (!lc_in_flight(c.st->d.phase))
        reset_vehicle(&c, &c.st->d);
    lc_state_unlock(c.st);

    lc_server_t *srv = lc_server_create(LC_NAME_SENSOR_SIM);
    if (srv == NULL)
        return EXIT_FAILURE;

    if (lc_timer_pulse(lc_server_self_coid(srv), LC_PULSE_TICK, 0, TICK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[sensor_sim] ready: physics at %d Hz, flight time x%.0f\n", 1000 / TICK_MS, c.scale);
    fflush(stdout);

    lc_server_run(srv, on_msg, on_pulse, &c);
    lc_server_destroy(srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
