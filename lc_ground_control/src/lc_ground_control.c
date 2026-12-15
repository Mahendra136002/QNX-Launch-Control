/*
 * lc_ground_console.c - Operator console (client of the flight director).
 *
 * Commands the flight director (start count, hold, resume, scrub,
 * Go/No-Go board) and can also query any monitor directly to measure
 * message-passing latency. A separate thread owns a private channel and
 * prints alert pulses (phase changes, countdown calls, redlines) the
 * moment they arrive.
 *
 * Also reads the shared state directly ("tel") for a live telemetry view.
 *
 * Usage: lc_ground_control
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "lc_common.h"

#define MON_DEADLINE_MS   200    /* direct monitor queries                 */
#define DIR_DEADLINE_MS  2000    /* director may be polling 6 monitors     */

static int dir_coid = -1;
static lc_state_t *st;

/* ---------------- alert thread: receives pulses ---------------- */

static void *alert_thread(void *arg)
{
    int chid = *(int *)arg;
    struct _pulse p;
    char tbuf[16];

    for (;;) {
        int rcvid = MsgReceive(chid, &p, sizeof p, NULL);
        if (rcvid == -1) {
            if (errno == EINTR)
                continue;
            perror("alert MsgReceive");
            return NULL;
        }
        if (rcvid != 0) {                 /* nobody should send us messages */
            MsgError(rcvid, ENOSYS);
            continue;
        }

        int v = p.value.sival_int;
        switch (p.code) {
        case LC_PULSE_PHASE:
            printf("\n  >> %s  PHASE: %s\n",
                   lc_fmt_tminus(lc_unpack_c(v), tbuf, sizeof tbuf),
                   lc_phase_str(lc_unpack_a(v)));
            break;
        case LC_PULSE_CLOCK:
            printf("\n  .. %s\n", lc_fmt_tminus(v, tbuf, sizeof tbuf));
            break;
        case LC_PULSE_REDLINE:
            printf("\n  !! REDLINE from %s: %s (measured %.1f)\n",
                   lc_proc_name(lc_unpack_a(v)), lc_reason_str(lc_unpack_b(v)),
                   lc_unpack_c(v) / 10.0);
            break;
        case LC_PULSE_CLEAR:
            printf("\n  -- %s back to GO\n", lc_proc_name(lc_unpack_a(v)));
            break;
        case LC_PULSE_TEMP_ALERT:
            printf("\n  !! TEMPERATURE %s: %s at %d C\n",
                   lc_zone_str(lc_unpack_a(v)), lc_temp_level_str(lc_unpack_b(v)),
                   lc_unpack_c(v));
            break;
        case LC_PULSE_ABORT:
            printf("\n  ** ABORT from %s: %s\n",
                   lc_proc_name(lc_unpack_a(v)), lc_reason_str(lc_unpack_b(v)));
            break;
        case LC_PULSE_EVENT:
            printf("\n  >> EVENT: %s (%s)\n",
                   lc_event_str(lc_unpack_b(v)), lc_proc_name(lc_unpack_a(v)));
            break;
        default:
            break;
        }
        printf("> ");
        fflush(stdout);
    }
}

/* ---------------- director commands ---------------- */

static void dir_cmd(int type, int value, const char *what)
{
    lc_req_t   q = { .type = (uint16_t)type, .value = value };
    lc_reply_t r;
    lc_send(dir_coid, &q, &r, DIR_DEADLINE_MS);

    if (r.status == LC_ACK)
        printf("  %s: accepted\n", what);
    else if (r.status == LC_NO_GO)
        printf("  %s: refused - NO-GO: %s (measured %.2f, limit %.2f)\n",
               what, lc_reason_str(r.reason), r.measured, r.limit);
    else if (r.status == LC_ERR)
        printf("  %s: not allowed in the current phase\n", what);
    else
        printf("  %s: no answer from flight director\n", what);
}

static void show_board(int poll_now)
{
    lc_req_t   q = { .type = LC_GET_BOARD,
                     .subtype = poll_now ? LC_BOARD_POLL_NOW : LC_BOARD_LAST };
    lc_board_t b;
    char tbuf[16];

    if (lc_send_raw(dir_coid, &q, sizeof q, &b, sizeof b, DIR_DEADLINE_MS) == -1) {
        printf("  no answer from flight director (%s)\n", strerror(errno));
        return;
    }

    printf("  ---- %s  phase %s  poll #%d ----\n",
           lc_fmt_tminus(b.mission_time_s, tbuf, sizeof tbuf),
           lc_phase_str(b.phase), b.poll_count);
    if (b.poll_count == 0) {
        printf("  no poll yet (use 'poll')\n");
        return;
    }
    for (int i = 0; i < LC_NUM_CHECKS; i++) {
        const lc_check_t *k = &b.check[i];
        printf("  %d %-11s %-6s %s", i + 1, lc_check_name(i), lc_status_str(k->status),
               k->status == LC_SKIP ? "disabled in config" : lc_reason_str(k->reason));
        if (k->status == LC_NO_GO && k->reason > LC_R_COMM)
            printf("  (%.2f / %.2f)", k->measured, k->limit);
        if (k->status != LC_SKIP)
            printf("  [%.0f us]", k->latency_us);
        printf("\n");
    }
    printf("  RESULT: %s\n", b.all_go ? "GO FOR LAUNCH" : "NO-GO");
    if (b.phase == LC_PH_HOLD)
        printf("  holding: %s - %s\n",
               b.hold_source >= 0 ? lc_check_name(b.hold_source) : "operator",
               lc_reason_str(b.hold_reason));
}

/* ---------------- telemetry (read-only view of shared state) ---------------- */

static void show_tel(void)
{
    if (st == NULL && (st = lc_state_attach(0)) == NULL) {
        printf("  no shared state yet (start lc_sensor_sim)\n");
        return;
    }
    lc_data_t d;
    char t[16];
    lc_state_snapshot(st, &d);
    printf("  %s  %-16s stage %d   alt %8.2f km   v %7.1f m/s (h %7.1f, v %7.1f)\n",
           lc_fmt_tminus(d.mission_time_s, t, sizeof t), lc_phase_str(d.phase), d.veh.stage,
           d.veh.alt_m / 1000.0, d.veh.vel_mps, d.veh.hvel_mps, d.veh.vvel_mps);
    printf("  accel %4.1f g   q %6.1f kPa   pitch %5.1f   mass %7.1f t   apo/peri %7.1f / %7.1f km\n",
           d.veh.accel_mps2 / 9.80665, d.veh.q_pa / 1000.0, d.veh.pitch_deg,
           d.veh.mass_kg / 1000.0, d.veh.apogee_km, d.veh.perigee_km);
    printf("  engines %-3s throttle %5.1f %%  chamber %5.1f %5.1f %5.1f   T engine %6.1f  pump %6.1f C\n",
           d.prop.engines_running ? "ON" : "off", d.prop.throttle_pct,
           d.prop.chamber_press_pct[0], d.prop.chamber_press_pct[1], d.prop.chamber_press_pct[2],
           d.temp_c[LC_ZONE_ENGINE], d.temp_c[LC_ZONE_TURBOPUMP]);
}

/* ---------------- direct monitor queries ---------------- */

static const char *mon_name(const char *s)
{
    static const struct { const char *shortname; int chk; } map[] = {
        { "wx", LC_CHK_WEATHER }, { "prop", LC_CHK_PROPULSION },
        { "range", LC_CHK_RANGE }, { "gnd", LC_CHK_GROUND },
        { "window", LC_CHK_WINDOW }, { "crew", LC_CHK_CREW },
    };
    for (size_t i = 0; i < sizeof map / sizeof map[0]; i++)
        if (strcmp(s, map[i].shortname) == 0)
            return lc_check_server(map[i].chk);
    return NULL;
}

static void query_monitor(const char *shortname, int n)
{
    const char *name = mon_name(shortname);
    if (name == NULL) {
        printf("  unknown monitor '%s' (wx, prop, range, gnd, window, crew)\n", shortname);
        return;
    }
    int coid = name_open(name, 0);
    if (coid == -1) {
        printf("  %s is not running\n", name);
        return;
    }

    lc_req_t   q = { .type = LC_STATUS_QUERY };
    lc_reply_t r;
    double min = 1e12, max = 0, sum = 0;
    int fails = 0;

    for (int i = 0; i < n; i++) {
        uint64_t t0 = ClockCycles();
        if (lc_send(coid, &q, &r, MON_DEADLINE_MS) == -1)
            fails++;
        double us = lc_cycles_to_us(ClockCycles() - t0);
        if (us < min) min = us;
        if (us > max) max = us;
        sum += us;
    }

    printf("  %-14s %-6s %s", name, lc_status_str(r.status), lc_reason_str(r.reason));
    if (r.status == LC_NO_GO && r.reason > LC_R_COMM)
        printf("  (%.2f / %.2f)", r.measured, r.limit);
    printf("\n");
    if (n == 1)
        printf("  round trip: %.1f us\n", min);
    else
        printf("  %d queries: min %.1f us, avg %.1f us, max %.1f us, failures %d\n",
               n, min, sum / n, max, fails);
    name_close(coid);
}

/* ---------------- main ---------------- */

static void help(void)
{
    printf("  Flight director:\n"
           "    start [sec]     start the count (default from limits.cfg, e.g. start -700)\n"
           "    hold            operator hold\n"
           "    resume          resume (runs a fresh Go/No-Go poll first)\n"
           "    scrub           end this launch attempt\n"
           "    abort           abort (pad: engines safed / flight: termination)\n"
           "    board           show the last Go/No-Go poll\n"
           "    poll            run a Go/No-Go poll now and show it\n"
           "  Monitors (direct):\n"
           "    query <m>       one status query, m = wx prop range gnd window crew\n"
           "    bench <m>       1000 queries, show latency\n"
           "  Vehicle:\n"
           "    tel             live telemetry snapshot\n"
           "  help, quit\n");
}

int main(void)
{
    /* private channel for alert pulses */
    static int chid;
    chid = ChannelCreate(0);
    if (chid == -1) {
        perror("ChannelCreate");
        return EXIT_FAILURE;
    }
    pthread_t tid;
    if (pthread_create(&tid, NULL, alert_thread, &chid) != 0) {
        fprintf(stderr, "cannot start alert thread\n");
        return EXIT_FAILURE;
    }

    printf("Connecting to %s ...\n", LC_NAME_FLIGHT_DIRECTOR);
    dir_coid = lc_connect(LC_NAME_FLIGHT_DIRECTOR, 20, 250);
    if (dir_coid == -1)
        return EXIT_FAILURE;

    if (lc_subscribe(dir_coid, chid, DIR_DEADLINE_MS) == 0)
        printf("Subscribed to flight director alerts\n");
    else
        printf("Warning: could not subscribe to alerts\n");

    help();

    char line[80], cmd[16], arg[16];
    for (;;) {
        printf("> ");
        fflush(stdout);
        if (fgets(line, sizeof line, stdin) == NULL)
            break;

        arg[0] = '\0';
        if (sscanf(line, "%15s %15s", cmd, arg) < 1)
            continue;

        if      (strcmp(cmd, "start")  == 0) dir_cmd(LC_START_COUNT, arg[0] ? atoi(arg) : 0, "start");
        else if (strcmp(cmd, "hold")   == 0) dir_cmd(LC_HOLD,   0, "hold");
        else if (strcmp(cmd, "resume") == 0) dir_cmd(LC_RESUME, 0, "resume");
        else if (strcmp(cmd, "scrub")  == 0) dir_cmd(LC_SCRUB,  0, "scrub");
        else if (strcmp(cmd, "abort")  == 0) dir_cmd(LC_ABORT,  0, "abort");
        else if (strcmp(cmd, "tel")    == 0) show_tel();
        else if (strcmp(cmd, "board")  == 0) show_board(0);
        else if (strcmp(cmd, "poll")   == 0) show_board(1);
        else if (strcmp(cmd, "query")  == 0) query_monitor(arg, 1);
        else if (strcmp(cmd, "bench")  == 0) query_monitor(arg, 1000);
        else if (strcmp(cmd, "help")   == 0) help();
        else if (strcmp(cmd, "quit")   == 0 || strcmp(cmd, "q") == 0) break;
        else printf("  unknown command, type help\n");
    }

    lc_disconnect(dir_coid);
    return EXIT_SUCCESS;
}
