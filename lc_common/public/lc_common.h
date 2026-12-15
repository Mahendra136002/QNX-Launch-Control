/*
 * lc_common.h - The one header every project includes.
 * Pulls in all shared definitions and declares the lc_common library API.
 */
#ifndef LC_COMMON_H
#define LC_COMMON_H

#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include <sys/neutrino.h>

#include "lc_msgs.h"
#include "lc_pulses.h"
#include "lc_names.h"
#include "lc_state.h"

/* ---------------- server_loop.c ---------------- */
typedef struct lc_server lc_server_t;

/* on_msg must answer with lc_reply() (or MsgReply/MsgError) before returning */
typedef void (*lc_msg_fn)(lc_server_t *srv, int rcvid, const lc_req_t *req, void *ctx);
typedef void (*lc_pulse_fn)(lc_server_t *srv, const struct _pulse *p, void *ctx);

lc_server_t *lc_server_create(const char *name);
int  lc_server_chid(const lc_server_t *srv);
int  lc_server_self_coid(const lc_server_t *srv);   /* for timers that pulse yourself */
int  lc_server_run(lc_server_t *srv, lc_msg_fn on_msg, lc_pulse_fn on_pulse, void *ctx);
void lc_server_stop(lc_server_t *srv);
void lc_server_destroy(lc_server_t *srv);
int  lc_reply(int rcvid, const lc_reply_t *r);
int  lc_server_notify(lc_server_t *srv, int code, int32_t value); /* pulse all subscribers */

/* ---------------- client_util.c ---------------- */
int  lc_connect(const char *name, int tries, unsigned delay_ms);  /* coid or -1 */
void lc_disconnect(int coid);
int  lc_send(int coid, const lc_req_t *req, lc_reply_t *reply, unsigned timeout_ms);
int  lc_send_raw(int coid, const void *req, size_t req_len,
                 void *reply, size_t reply_len, unsigned timeout_ms);
int  lc_subscribe(int coid, int my_chid, unsigned timeout_ms);
const char *lc_check_name(int chk);              /* "WEATHER", "PROPULSION", ... */
const char *lc_check_server(int chk);            /* "lc_wx_mon", ...             */
char       *lc_fmt_tminus(double t, char *buf, size_t n);   /* "T-00:10:00"   */
const char *lc_status_str(int status);
const char *lc_reason_str(int reason);
const char *lc_proc_name(int id);
const char *lc_phase_str(int phase);
const char *lc_zone_str(int zone);
const char *lc_temp_level_str(int level);
const char *lc_event_str(int ev);
int         lc_phase_from_str(const char *s);    /* -1 if unknown */
uint64_t lc_now_ns(void);
double   lc_cycles_to_us(uint64_t cycles);

/* ---------------- shm_util.c ---------------- */
lc_state_t *lc_state_attach(int create_if_missing);
void lc_state_detach(lc_state_t *s);
void lc_state_remove(void);                      /* unlink the object (shutdown) */
void lc_state_lock(lc_state_t *s);
void lc_state_unlock(lc_state_t *s);
void lc_state_snapshot(lc_state_t *s, lc_data_t *out);
void lc_state_defaults(lc_data_t *d);

/* ---------------- heartbeat.c ---------------- */
int lc_timer_pulse(int coid, int code, int32_t value, unsigned period_ms, timer_t *out);
/* call from your main loop every tick (>= 10 Hz): sends a heartbeat to
 * health_mon every period_ms, finding health_mon when it appears.
 * Returns 1 if heartbeats are being delivered. */
int lc_heartbeat_ensure(int my_id, unsigned period_ms);

/* ---------------- monitor.c ----------------
 * Everything a Go/No-Go monitor needs: server, scan timer, heartbeat,
 * STATUS_QUERY answering, and REDLINE/CLEAR pulses on every change.
 * A monitor only writes its evaluate() function.                       */
typedef struct {
    const char *name;           /* registered name, e.g. LC_NAME_WX_MON         */
    int         id;             /* lc_proc_id_t                                 */
    unsigned    scan_hz;        /* how often to evaluate between polls          */
    /* fill r with GO / NO_GO / NA and the FIRST failing check */
    void (*evaluate)(const lc_data_t *d, lc_reply_t *r, void *ctx);
    /* optional: extra work every scan (e.g. range safety abort) */
    void (*on_scan)(lc_server_t *srv, const lc_data_t *d, void *ctx);
    void       *ctx;
} lc_monitor_def_t;

int lc_monitor_run(const lc_monitor_def_t *def);   /* runs until the process exits */

/* ---------------- config.c ---------------- */
typedef struct lc_cfg lc_cfg_t;
lc_cfg_t   *lc_cfg_load(const char *path);       /* NULL if file missing */
float       lc_cfg_float(const lc_cfg_t *c, const char *key, float def);
int         lc_cfg_int(const lc_cfg_t *c, const char *key, int def);
const char *lc_cfg_str(const lc_cfg_t *c, const char *key, const char *def);
void        lc_cfg_free(lc_cfg_t *c);

#endif /* LC_COMMON_H */
