/*
 * heartbeat.c - Periodic timers that deliver pulses.
 *
 * lc_timer_pulse(): a kernel timer that sends a pulse every period_ms.
 * Use it with lc_server_self_coid() for your own control loop tick
 * (no sleep(), no drift, no busy-waiting).
 *
 * lc_heartbeat_ensure(): call it every tick of your main loop; it finds
 * health_mon (also after health_mon restarts) and sends a heartbeat pulse
 * every period_ms.
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "lc_common.h"

int lc_timer_pulse(int coid, int code, int32_t value, unsigned period_ms, timer_t *out)
{
    struct sigevent ev;
    timer_t t;

    SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, code, value);

    if (timer_create(CLOCK_MONOTONIC, &ev, &t) == -1) {
        fprintf(stderr, "timer_create failed: %s\n", strerror(errno));
        return -1;
    }

    struct itimerspec its;
    memset(&its, 0, sizeof its);
    its.it_value.tv_sec  = period_ms / 1000u;
    its.it_value.tv_nsec = (long)(period_ms % 1000u) * 1000000L;
    its.it_interval      = its.it_value;

    if (timer_settime(t, 0, &its, NULL) == -1) {
        fprintf(stderr, "timer_settime failed: %s\n", strerror(errno));
        timer_delete(t);
        return -1;
    }
    if (out != NULL)
        *out = t;
    return 0;
}

/* heartbeat state for this process */
static int      hb_coid = -1;
static uint64_t hb_last_try_ns, hb_last_sent_ns;

/*
 * Called from the program's OWN main loop (its tick handler), not from a
 * kernel timer. If the program hangs, its loop stops, the heartbeats stop,
 * and health_mon notices - so this detects hangs as well as crashes.
 */
int lc_heartbeat_ensure(int my_id, unsigned period_ms)
{
    uint64_t now = lc_now_ns();

    if (hb_coid == -1) {
        if (now - hb_last_try_ns < 1000000000ULL)
            return 0;                       /* look for health_mon once a second */
        hb_last_try_ns = now;
        hb_coid = name_open(LC_NAME_HEALTH_MON, 0);
        if (hb_coid == -1)
            return 0;
        printf("[%s] heartbeat to health_mon started\n", lc_proc_name(my_id));
        fflush(stdout);
    }

    if (now - hb_last_sent_ns >= (uint64_t)period_ms * 1000000ULL) {
        if (MsgSendPulse(hb_coid, -1, LC_PULSE_HEARTBEAT, my_id) == -1) {
            name_close(hb_coid);            /* health_mon gone: find it again later */
            hb_coid = -1;
            return 0;
        }
        hb_last_sent_ns = now;
    }
    return 1;
}
