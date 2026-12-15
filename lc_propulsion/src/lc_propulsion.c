/*
 * lc_propulsion.c - Engine controller.
 *
 * Server name : lc_propulsion    Priority : 50        Loop : 50 Hz
 *
 * Commands (from the flight director, and SHUTDOWN from gnc):
 *   LC_IGNITE     engines on at 100 % (stage given by the shared state)
 *   LC_SHUTDOWN   engines off -> MECO (stage 1) / SECO (stage 2) event
 *   LC_THROTTLE   value = percent (40..100)
 *   LC_STATUS_QUERY  while running: GO only if every engine has reached
 *                    >= propulsion.min_chamber_pct (the ignition check)
 * Loop: watches propellant; when a stage runs dry it shuts down by itself
 * and reports MECO / DEPLETION.
 * Every event goes UP as a pulse to subscribers (the flight director).
 *
 * Usage: lc_propulsion [limits.cfg]
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>

#include "lc_common.h"

#define TICK_MS       20
#define HEARTBEAT_MS  100

typedef struct {
    lc_server_t *srv;
    lc_state_t  *st;
    float        min_chamber_pct;
    float        s1_reserve_kg;
} prop_ctx_t;

static void event(prop_ctx_t *c, int ev)
{
    printf("[propulsion] EVENT: %s\n", lc_event_str(ev));
    fflush(stdout);
    lc_server_notify(c->srv, LC_PULSE_EVENT, lc_pack(LC_ID_PROPULSION, ev, 0));
}

static void set_engines(prop_ctx_t *c, int on, float throttle)
{
    lc_state_lock(c->st);
    c->st->d.prop.engines_running = (uint8_t)on;
    c->st->d.prop.throttle_pct    = throttle;
    lc_state_unlock(c->st);
}

/* lowest chamber pressure among the engines of the current stage */
static float min_chamber(const lc_data_t *d)
{
    int n = (d->veh.stage == 1) ? LC_NUM_ENGINES : 1;
    float m = 1000.0f;
    for (int i = 0; i < n; i++)
        if (d->prop.chamber_press_pct[i] < m)
            m = d->prop.chamber_press_pct[i];
    return m;
}

static void tick(prop_ctx_t *c)
{
    lc_data_t d;
    lc_state_snapshot(c->st, &d);

    if (d.prop.engines_running && lc_in_flight(d.phase)) {
        if (d.veh.stage == 1 && d.veh.prop1_kg <= c->s1_reserve_kg) {
            set_engines(c, 0, 0.0f);
            event(c, LC_EV_MECO);
        } else if (d.veh.stage == 2 && d.veh.prop2_kg <= 0.0f) {
            set_engines(c, 0, 0.0f);
            event(c, LC_EV_DEPLETION);
        }
    }
    lc_heartbeat_ensure(LC_ID_PROPULSION, HEARTBEAT_MS);
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv;
    if (p->code == LC_PULSE_TICK)
        tick((prop_ctx_t *)ctx);
}

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    prop_ctx_t *c = ctx;
    lc_reply_t r = { .status = LC_ACK };
    lc_data_t d;
    lc_state_snapshot(c->st, &d);

    switch (req->type) {
    case LC_IGNITE:
        if (!d.prop.engines_running) {
            set_engines(c, 1, 100.0f);
            printf("[propulsion] IGNITION stage %d\n", d.veh.stage);
            event(c, LC_EV_IGNITION);
        }
        break;

    case LC_SHUTDOWN:
        if (d.prop.engines_running) {
            set_engines(c, 0, 0.0f);
            if (!lc_in_flight(d.phase))
                event(c, LC_EV_SHUTDOWN);
            else
                event(c, d.veh.stage == 1 ? LC_EV_MECO : LC_EV_SECO);
        }
        break;

    case LC_THROTTLE: {
        float t = (float)req->value;
        if (t < 40.0f)  t = 40.0f;
        if (t > 100.0f) t = 100.0f;
        if (d.prop.engines_running) {
            lc_state_lock(c->st);
            c->st->d.prop.throttle_pct = t;
            lc_state_unlock(c->st);
            printf("[propulsion] throttle %.0f %%\n", t);
            fflush(stdout);
        }
        r.measured = t;
        break;
    }

    case LC_STATUS_QUERY:
        r.status = LC_GO;
        if (d.prop.engines_running) {
            float m = min_chamber(&d);
            if (m < c->min_chamber_pct) {
                r.status = LC_NO_GO;
                r.reason = LC_R_ENGINE_CHAMBER;
                r.measured = m;
                r.limit = c->min_chamber_pct;
            }
        }
        break;

    default:
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply(rcvid, &r);
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    static prop_ctx_t c;

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[propulsion] %s not found, using built-in values\n", cfg_path);
    c.min_chamber_pct = lc_cfg_float(cfg, "propulsion.min_chamber_pct", 90.0f);
    c.s1_reserve_kg   = lc_cfg_float(cfg, "propulsion.s1_reserve_kg", 2000.0f);
    lc_cfg_free(cfg);

    c.st = lc_state_attach(1);
    if (c.st == NULL)
        return EXIT_FAILURE;

    c.srv = lc_server_create(LC_NAME_PROPULSION);
    if (c.srv == NULL)
        return EXIT_FAILURE;

    if (lc_timer_pulse(lc_server_self_coid(c.srv), LC_PULSE_TICK, 0, TICK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[propulsion] ready: ignition check needs >= %.0f %% chamber pressure\n",
           c.min_chamber_pct);
    fflush(stdout);

    lc_server_run(c.srv, on_msg, on_pulse, &c);
    lc_server_destroy(c.srv);
    lc_state_detach(c.st);
    return EXIT_SUCCESS;
}
