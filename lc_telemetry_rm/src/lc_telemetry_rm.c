/*
 * lc_telemetry_rm.c - Telemetry resource manager + flight logger.
 *
 * Priority : 10 (lowest)     Must run as root (it registers paths)
 *
 * A QNX resource manager: it adds files to the path space that any
 * program or shell user can open with ordinary POSIX calls.
 *
 *   cat /dev/rocket/telemetry     live vehicle state (shared memory snapshot)
 *   cat /dev/rocket/board         last Go/No-Go poll
 *   echo hold   > /dev/rocket/cmd     operator commands, forwarded to the
 *   echo resume > /dev/rocket/cmd     flight director as PULSES (pulses go UP
 *   echo scrub  > /dev/rocket/cmd     the hierarchy without blocking)
 *   echo abort  > /dev/rocket/cmd
 *
 * It also writes a CSV flight log (telemetry.log_file) twice a second
 * whenever a count or flight is in progress.
 *
 * Usage: lc_telemetry_rm [limits.cfg]
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>

#include "lc_common.h"

#define TICK_MS       100
#define HEARTBEAT_MS  100
#define TXT_MAX       4096

static resmgr_connect_funcs_t connect_funcs;
static resmgr_io_funcs_t      io_funcs;
static iofunc_attr_t          attr_tel, attr_board, attr_cmd;

static lc_state_t *st;
static int   dir_coid = -1;
static FILE *logf;
static char  log_path[128];

static char  tel_txt[TXT_MAX],   board_txt[TXT_MAX];
static int   tel_len,            board_len;

/* ------------------------------------------------------------------ */
/* text rendering                                                      */
/* ------------------------------------------------------------------ */

static int render_telemetry(char *b, size_t n)
{
    lc_data_t d;
    char t[16];
    lc_state_snapshot(st, &d);
    lc_fmt_tminus(d.mission_time_s, t, sizeof t);

    return snprintf(b, n,
        "%s   phase %-16s  stage %d\n"
        "altitude     %9.2f km      downrange %9.1f km\n"
        "velocity     %9.1f m/s     horiz %8.1f  vert %8.1f m/s\n"
        "acceleration %9.2f g       dyn. pressure %8.1f kPa\n"
        "mass         %9.1f t       pitch %6.1f deg (cmd %6.1f)\n"
        "orbit        apogee %8.1f km   perigee %8.1f km\n"
        "engines      %-3s  throttle %5.1f %%  chamber %5.1f %5.1f %5.1f %%\n"
        "propellant   stage1 %8.1f t   stage2 %8.1f t\n"
        "temperature  engine %6.1f  turbopump %6.1f  avionics %5.1f  battery %5.1f C\n"
        "fairing %s   payload %s   window slip %+.0f s\n",
        t, lc_phase_str(d.phase), d.veh.stage,
        d.veh.alt_m / 1000.0, d.veh.downrange_m / 1000.0,
        d.veh.vel_mps, d.veh.hvel_mps, d.veh.vvel_mps,
        d.veh.accel_mps2 / 9.80665, d.veh.q_pa / 1000.0,
        d.veh.mass_kg / 1000.0, d.veh.pitch_deg, d.veh.pitch_cmd_deg,
        d.veh.apogee_km, d.veh.perigee_km,
        d.prop.engines_running ? "ON" : "off", d.prop.throttle_pct,
        d.prop.chamber_press_pct[0], d.prop.chamber_press_pct[1], d.prop.chamber_press_pct[2],
        d.veh.prop1_kg / 1000.0, d.veh.prop2_kg / 1000.0,
        d.temp_c[LC_ZONE_ENGINE], d.temp_c[LC_ZONE_TURBOPUMP],
        d.temp_c[LC_ZONE_AVIONICS], d.temp_c[LC_ZONE_BATTERY],
        d.veh.fairing_attached ? "on " : "off", d.veh.payload_attached ? "on " : "off",
        d.win.slip_s);
}

static int render_board(char *b, size_t n)
{
    lc_data_t d;
    char t[16];
    lc_state_snapshot(st, &d);
    const lc_board_t *bd = &d.board;
    int len = snprintf(b, n, "GO/NO-GO POLL #%d at %s   phase %s\n", bd->poll_count,
                       lc_fmt_tminus(bd->mission_time_s, t, sizeof t), lc_phase_str(d.phase));
    if (bd->poll_count == 0)
        return len + snprintf(b + len, n - len, "no poll yet\n");

    for (int i = 0; i < LC_NUM_CHECKS && len < (int)n; i++) {
        const lc_check_t *k = &bd->check[i];
        len += snprintf(b + len, n - len, "%d %-11s %-6s %s\n", i + 1, lc_check_name(i),
                        lc_status_str(k->status),
                        k->status == LC_SKIP ? "disabled in config" : lc_reason_str(k->reason));
    }
    if (len < (int)n)
        len += snprintf(b + len, n - len, "RESULT: %s\n", bd->all_go ? "GO FOR LAUNCH" : "NO-GO");
    return len < (int)n ? len : (int)n - 1;
}

/* ------------------------------------------------------------------ */
/* resource manager handlers                                           */
/* ------------------------------------------------------------------ */

static int io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    char *buf; int *len;
    if ((void *)ocb->attr == (void *)&attr_tel) { buf = tel_txt;   len = &tel_len; }
    else if ((void *)ocb->attr == (void *)&attr_board) { buf = board_txt; len = &board_len; }
    else return EBADF;

    /* render a fresh snapshot at the start of each read-through */
    if (ocb->offset == 0)
        *len = (buf == tel_txt) ? render_telemetry(buf, TXT_MAX) : render_board(buf, TXT_MAX);

    int remain = *len - (int)ocb->offset;
    int nbytes = remain < (int)msg->i.nbytes ? remain : (int)msg->i.nbytes;
    if (nbytes > 0) {
        SETIOV(ctp->iov, buf + ocb->offset, nbytes);
        _IO_SET_READ_NBYTES(ctp, nbytes);
        ocb->offset += nbytes;
        return _RESMGR_NPARTS(1);
    }
    _IO_SET_READ_NBYTES(ctp, 0);
    return _RESMGR_NPARTS(0);
}

static void forward_cmd(const char *s)
{
    int cmd;
    if      (strncasecmp(s, "hold", 4) == 0)   cmd = LC_HOLD;
    else if (strncasecmp(s, "resume", 6) == 0) cmd = LC_RESUME;
    else if (strncasecmp(s, "scrub", 5) == 0)  cmd = LC_SCRUB;
    else if (strncasecmp(s, "abort", 5) == 0)  cmd = LC_ABORT;
    else {
        printf("[telemetry_rm] unknown command '%s' (hold, resume, scrub, abort)\n", s);
        fflush(stdout);
        return;
    }
    if (dir_coid == -1)
        dir_coid = name_open(LC_NAME_FLIGHT_DIRECTOR, 0);
    if (dir_coid == -1 || MsgSendPulse(dir_coid, -1, LC_PULSE_CMD, cmd) == -1) {
        printf("[telemetry_rm] flight director not reachable\n");
        if (dir_coid != -1) { name_close(dir_coid); dir_coid = -1; }
    } else {
        printf("[telemetry_rm] operator command '%s' sent to flight director\n", s);
    }
    fflush(stdout);
}

static int io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb)
{
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK)
        return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE)
        return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    char buf[64];
    size_t n = nbytes < sizeof buf - 1 ? nbytes : sizeof buf - 1;
    if (resmgr_msgread(ctp, buf, n, sizeof(msg->i)) == -1)
        return errno;
    buf[n] = '\0';
    char *nl = strpbrk(buf, "\r\n");
    if (nl != NULL)
        *nl = '\0';

    forward_cmd(buf);

    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return _RESMGR_NPARTS(0);
}

/* ------------------------------------------------------------------ */
/* periodic: heartbeat + CSV log                                       */
/* ------------------------------------------------------------------ */

static int on_tick(message_context_t *ctp, int code, unsigned flags, void *handle)
{
    (void)ctp; (void)code; (void)flags; (void)handle;
    static unsigned n;

    lc_heartbeat_ensure(LC_ID_TELEMETRY, HEARTBEAT_MS);

    if (++n % 5 != 0 || logf == NULL)       /* log at 2 Hz */
        return 0;

    lc_data_t d;
    lc_state_snapshot(st, &d);
    if (d.phase == LC_PH_IDLE)
        return 0;
    fprintf(logf, "%.1f,%s,%d,%.3f,%.3f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.1f,%.1f\n",
            d.mission_time_s, lc_phase_str(d.phase), d.veh.stage,
            d.veh.alt_m / 1000.0, d.veh.downrange_m / 1000.0,
            d.veh.vel_mps, d.veh.hvel_mps, d.veh.vvel_mps,
            d.veh.accel_mps2 / 9.80665, d.veh.q_pa / 1000.0,
            d.veh.mass_kg / 1000.0, d.veh.pitch_deg,
            d.prop.engines_running, d.prop.throttle_pct,
            d.temp_c[LC_ZONE_ENGINE], d.temp_c[LC_ZONE_TURBOPUMP],
            d.veh.apogee_km, d.veh.perigee_km);
    fflush(logf);
    return 0;
}

/* ------------------------------------------------------------------ */
/* main                                                                */
/* ------------------------------------------------------------------ */

static int attach_path(dispatch_t *dpp, resmgr_attr_t *ra, const char *path,
                       iofunc_attr_t *attr, mode_t mode)
{
    iofunc_attr_init(attr, S_IFREG | mode, NULL, NULL);
    if (resmgr_attach(dpp, ra, path, _FTYPE_ANY, 0,
                      &connect_funcs, &io_funcs, attr) == -1) {
        fprintf(stderr, "[telemetry_rm] cannot register %s: %s (run as root)\n",
                path, strerror(errno));
        return -1;
    }
    return 0;
}

int main(int argc, char *argv[])
{
    const char *cfg_path = (argc > 1) ? argv[1] : "limits.cfg";
    lc_cfg_t *cfg = lc_cfg_load(cfg_path);
    snprintf(log_path, sizeof log_path, "%s",
             lc_cfg_str(cfg, "telemetry.log_file", "/tmp/lc_flight_log.csv"));
    lc_cfg_free(cfg);

    st = lc_state_attach(1);
    if (st == NULL)
        return EXIT_FAILURE;

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) {
        perror("dispatch_create");
        return EXIT_FAILURE;
    }

    resmgr_attr_t ra;
    memset(&ra, 0, sizeof ra);
    ra.nparts_max = 1;
    ra.msg_max_size = 2048;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read  = io_read;
    io_funcs.write = io_write;

    if (attach_path(dpp, &ra, "/dev/rocket/telemetry", &attr_tel, 0444) == -1 ||
        attach_path(dpp, &ra, "/dev/rocket/board", &attr_board, 0444) == -1 ||
        attach_path(dpp, &ra, "/dev/rocket/cmd", &attr_cmd, 0666) == -1)
        return EXIT_FAILURE;

    /* periodic pulse into the same dispatch loop */
    int code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, on_tick, NULL);
    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    if (code == -1 || coid == -1 ||
        lc_timer_pulse(coid, code, 0, TICK_MS, NULL) == -1) {
        fprintf(stderr, "[telemetry_rm] cannot set up timer pulse\n");
        return EXIT_FAILURE;
    }

    logf = fopen(log_path, "w");
    if (logf != NULL)
        fprintf(logf, "t_s,phase,stage,alt_km,downrange_km,vel_mps,hvel_mps,vvel_mps,"
                      "accel_g,q_kpa,mass_t,pitch_deg,engines,throttle,t_engine_c,"
                      "t_turbopump_c,apogee_km,perigee_km\n");
    else
        printf("[telemetry_rm] cannot open log %s, logging off\n", log_path);

    printf("[telemetry_rm] ready: /dev/rocket/telemetry, /dev/rocket/board, /dev/rocket/cmd"
           "  log: %s\n", logf ? log_path : "(off)");
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) {
            perror("dispatch_block");
            return EXIT_FAILURE;
        }
        dispatch_handler(ctp);
    }
}
