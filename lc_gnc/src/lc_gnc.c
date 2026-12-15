/*
 * lc_gnc.c - Guidance, navigation and control.
 *
 * Server name : lc_gnc           Priority : 55        Loop : 50 Hz
 *
 * Every 20 ms: reads the vehicle state, computes the pitch command
 * (guidance.c) and writes it to the shared state for sensor_sim.
 * In the last 300 m/s before orbital speed it throttles stage 2 down to
 * 40 % for a precise cutoff, and when the orbit is reached it sends
 * LC_SHUTDOWN to propulsion (SECO).
 * gnc -> propulsion goes DOWN the send hierarchy: safe.
 *
 * Usage: lc_gnc [limits.cfg]
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/dispatch.h>

#include "lc_common.h"
#include "guidance.h"

#define TICK_MS       20
#define HEARTBEAT_MS  100

typedef struct {
    lc_state_t  *st;
    gnc_params_t G;
    double       cmd;
    int          prop_coid;
    int          cutoff_sent;
    int          terminal_sent;
    uint64_t     max_loop_ns;    /* worst-case loop time, for the demo */
} gnc_ctx_t;

/* one command to propulsion; returns 1 if acknowledged */
static int prop_cmd(gnc_ctx_t *c, int type, int value)
{
    if (c->prop_coid == -1)
        c->prop_coid = name_open(LC_NAME_PROPULSION, 0);
    if (c->prop_coid == -1) {
        printf("[gnc] cannot reach propulsion!\n");
        return 0;
    }
    lc_req_t q = { .type = (uint16_t)type, .value = value };
    lc_reply_t r;
    if (lc_send(c->prop_coid, &q, &r, 100) == 0 && r.status == LC_ACK)
        return 1;
    if (r.reason == LC_R_COMM) {
        name_close(c->prop_coid);
        c->prop_coid = -1;
    }
    return 0;
}

static void send_cutoff(gnc_ctx_t *c, const lc_data_t *d)
{
    if (prop_cmd(c, LC_SHUTDOWN, 0)) {
        c->cutoff_sent = 1;
        printf("[gnc] orbit reached: perigee %.1f km, apogee %.1f km -> cutoff\n",
               d->veh.perigee_km, d->veh.apogee_km);
    }
    fflush(stdout);
}

static void tick(gnc_ctx_t *c)
{
    uint64_t t0 = lc_now_ns();
    lc_data_t d;
    lc_state_snapshot(c->st, &d);

    if (lc_in_flight(d.phase)) {
        c->cmd = gnc_pitch_cmd(&c->G, &d, c->cmd);
        lc_state_lock(c->st);
        c->st->d.veh.pitch_cmd_deg = (float)c->cmd;
        lc_state_unlock(c->st);

        if (!c->terminal_sent && gnc_terminal(&c->G, &d) && prop_cmd(c, LC_THROTTLE, 40)) {
            c->terminal_sent = 1;
            printf("[gnc] terminal guidance: within 300 m/s of orbital speed, throttle 40 %%\n");
            fflush(stdout);
        }
        if (!c->cutoff_sent && gnc_orbit_reached(&c->G, &d))
            send_cutoff(c, &d);
    } else {
        c->cmd = 90.0;
        c->cutoff_sent = 0;
        c->terminal_sent = 0;
    }

    uint64_t dt = lc_now_ns() - t0;
    if (dt > c->max_loop_ns)
        c->max_loop_ns = dt;

    lc_heartbeat_ensure(LC_ID_GNC, HEARTBEAT_MS);
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv;
    if (p->code == LC_PULSE_TICK)
        tick((gnc_ctx_t *)ctx);
}

/* STATUS_QUERY: GO, measured = current pitch command,
 * limit = worst loop time so far in microseconds */
static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    gnc_ctx_t *c = ctx;
    if (req->type != LC_STATUS_QUERY) {
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply_t r = { .status = LC_GO, .measured = (float)c->cmd,
                     .limit = (float)(c->max_loop_ns / 1000.0) };
    lc_reply(rcvid, &r);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static gnc_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[gnc] %s not found, using built-in values\n", cfg_path);
    gnc_load(&c.G, cfg);
    lc_cfg_free(cfg);

    c.cmd = 90.0;
    c.prop_coid = -1;

    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    lc_server_t *srv = lc_server_create(LC_NAME_GNC);
    if (srv == NULL)
        return EXIT_FAILURE;

    if (lc_timer_pulse(lc_server_self_coid(srv), LC_PULSE_TICK, 0, TICK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[gnc] ready: guidance loop at %d Hz, target altitude %.0f km\n",
           1000 / TICK_MS, c.G.target_alt_m / 1000.0);
    fflush(stdout);

    lc_server_run(srv, on_msg, on_pulse, &c);
    lc_server_destroy(srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
