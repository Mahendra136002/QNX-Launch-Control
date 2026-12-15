/*
 * lc_health_mon.c - Heartbeat supervisor with automatic restart.
 *
 * Server name : lc_health_mon    Priority : 40
 * Start it FIRST: the other processes find it and start their heartbeat.
 *
 * Every process sends a heartbeat pulse every 100 ms from its own main loop
 * (heartbeat.c), so a crashed OR hung process goes silent.
 * health_mon checks the table every 50 ms. A process
 * that has been silent longer than health.timeout_ms is declared dead:
 *   - REDLINE pulse to subscribers (director / ground console)
 *   - if health.restart = 1: spawned again, with its planned priority
 * When it comes back, a CLEAR pulse is sent.
 * This is the QNX microkernel demo: one process dies, the system goes on.
 *
 * health_mon never sends messages to anyone (only pulses), so any process
 * may safely send it LC_GET_HEALTH (gnd_mon does).
 *
 * Usage: lc_health_mon [limits.cfg]
 */
#include <errno.h>
#include <sched.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>

#include "lc_common.h"

#define CHECK_MS 50

typedef struct {
    int      seen;          /* has ever sent a heartbeat          */
    int      alive;
    uint64_t last_ns;
    uint64_t restarted_ns;  /* when we last restarted it          */
} proc_t;

typedef struct {
    lc_server_t *srv;
    proc_t       p[LC_ID_COUNT];
    uint64_t     timeout_ns;
    int          restart;
    char         bin_dir[128];
    char         cfg_path[128];
} health_ctx_t;

/* planned priority of each process (lc_names.h) */
static int prio_of(int id)
{
    switch (id) {
    case LC_ID_TELEMETRY:       return LC_PRIO_TELEMETRY;
    case LC_ID_SENSOR_SIM:      return LC_PRIO_SENSOR_SIM;
    case LC_ID_WX_MON:          return LC_PRIO_WX_MON;
    case LC_ID_PROP_MON:        return LC_PRIO_PROP_MON;
    case LC_ID_RANGE_MON:       return LC_PRIO_RANGE_MON;
    case LC_ID_GND_MON:         return LC_PRIO_GND_MON;
    case LC_ID_WINDOW_MON:      return LC_PRIO_WINDOW_MON;
    case LC_ID_CREW_MON:        return LC_PRIO_CREW_MON;
    case LC_ID_PROPULSION:      return LC_PRIO_PROPULSION;
    case LC_ID_STAGING:         return LC_PRIO_STAGING;
    case LC_ID_GNC:             return LC_PRIO_GNC;
    case LC_ID_FLIGHT_DIRECTOR: return LC_PRIO_FLIGHT_DIRECTOR;
    default:                    return 10;
    }
}

static void restart_process(health_ctx_t *c, int id)
{
    char path[200];
    snprintf(path, sizeof path, "%s/lc_%s", c->bin_dir, lc_proc_name(id));

    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    struct sched_param sp = { .sched_priority = prio_of(id) };
    posix_spawnattr_setschedparam(&attr, &sp);
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSCHEDPARAM);

    char *argv[] = { path, c->cfg_path, NULL };
    pid_t pid;
    int rc = posix_spawn(&pid, path, NULL, &attr, argv, NULL);
    posix_spawnattr_destroy(&attr);

    if (rc == 0)
        printf("[health_mon] restarted %s (pid %d, priority %d)\n", path, (int)pid, prio_of(id));
    else
        printf("[health_mon] could not restart %s: %s\n", path, strerror(rc));
    fflush(stdout);
}

static void check(health_ctx_t *c)
{
    uint64_t now = lc_now_ns();

    /* collect restarted children so they do not stay as zombies */
    while (waitpid(-1, NULL, WNOHANG) > 0)
        ;

    for (int id = 1; id < LC_ID_COUNT; id++) {
        proc_t *p = &c->p[id];
        if (!p->seen || !p->alive)
            continue;
        if (now - p->last_ns > c->timeout_ns) {
            p->alive = 0;
            printf("[health_mon] !! %s missed its heartbeat (%.0f ms silent)\n",
                   lc_proc_name(id), (now - p->last_ns) / 1e6);
            fflush(stdout);
            lc_server_notify(c->srv, LC_PULSE_REDLINE, lc_pack(id, LC_R_HEARTBEAT, 0));
            if (c->restart && now - p->restarted_ns > 2000000000ULL) {
                p->restarted_ns = now;
                restart_process(c, id);
            }
        }
    }
}

static void on_pulse(lc_server_t *srv, const struct _pulse *p, void *ctx)
{
    (void)srv;
    health_ctx_t *c = ctx;

    if (p->code == LC_PULSE_TICK) {
        check(c);
        return;
    }
    if (p->code == LC_PULSE_HEARTBEAT) {
        int id = p->value.sival_int;
        if (id <= 0 || id >= LC_ID_COUNT)
            return;
        proc_t *pr = &c->p[id];
        if (!pr->seen)
            printf("[health_mon] %s registered\n", lc_proc_name(id));
        else if (!pr->alive) {
            printf("[health_mon] %s is back\n", lc_proc_name(id));
            /* reason HEARTBEAT tells the director: reconnect to this one */
            lc_server_notify(c->srv, LC_PULSE_CLEAR, lc_pack(id, LC_R_HEARTBEAT, 0));
        }
        fflush(stdout);
        pr->seen = 1;
        pr->alive = 1;
        pr->last_ns = lc_now_ns();
    }
}

static void on_msg(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx)
{
    (void)srv;
    health_ctx_t *c = ctx;

    if (req->type != LC_GET_HEALTH) {
        MsgError(rcvid, ENOSYS);
        return;
    }
    lc_reply_t r = { .status = LC_GO, .reason = LC_R_NONE };
    int dead = 0;
    for (int id = 1; id < LC_ID_COUNT; id++) {
        if (c->p[id].seen && !c->p[id].alive) {
            if (dead == 0) {
                r.status = LC_NO_GO;
                r.reason = LC_R_HEARTBEAT;
                r.limit  = (float)id;       /* first dead process id */
            }
            dead++;
        }
    }
    r.measured = (float)dead;
    lc_reply(rcvid, &r);
}

int main(int argc, char *argv[])
{
    static health_ctx_t c;
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    snprintf(c.cfg_path, sizeof c.cfg_path, "%s", cfg_path);

    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    if (cfg == NULL)
        printf("[health_mon] %s not found, using defaults\n", cfg_path);
    c.timeout_ns = (uint64_t)lc_cfg_int(cfg, "health.timeout_ms", 300) * 1000000ULL;
    c.restart    = lc_cfg_int(cfg, "health.restart", 1);
    snprintf(c.bin_dir, sizeof c.bin_dir, "%s", lc_cfg_str(cfg, "health.bin_dir", "/tmp"));
    lc_cfg_free(cfg);

    c.srv = lc_server_create(LC_NAME_HEALTH_MON);
    if (c.srv == NULL)
        return EXIT_FAILURE;

    if (lc_timer_pulse(lc_server_self_coid(c.srv), LC_PULSE_TICK, 0, CHECK_MS, NULL) == -1)
        return EXIT_FAILURE;

    printf("[health_mon] ready: timeout %llu ms, restart %s (binaries in %s)\n",
           (unsigned long long)(c.timeout_ns / 1000000ULL), c.restart ? "ON" : "OFF", c.bin_dir);
    fflush(stdout);

    lc_server_run(c.srv, on_msg, on_pulse, &c);
    lc_server_destroy(c.srv);
    return EXIT_SUCCESS;
}
