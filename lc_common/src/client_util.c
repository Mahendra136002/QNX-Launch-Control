/*
 * client_util.c - Client-side helpers: connect, send with deadline,
 * subscribe to alerts, and readable names for codes.
 */
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>

#include "lc_common.h"

int lc_connect(const char *name, int tries, unsigned delay_ms)
{
    for (int i = 0; i < tries; i++) {
        int coid = name_open(name, 0);
        if (coid != -1)
            return coid;
        usleep(delay_ms * 1000u);
    }
    fprintf(stderr, "lc_connect: server '%s' not found (is it running?)\n", name);
    return -1;
}

void lc_disconnect(int coid)
{
    if (coid != -1)
        name_close(coid);
}

/*
 * Send a request and wait for the reply, but never longer than timeout_ms.
 * The kernel enforces the deadline (TimerTimeout). On any failure the
 * reply is filled in as NO_GO, so callers fail safe automatically.
 */
int lc_send_raw(int coid, const void *req, size_t req_len,
                void *reply, size_t reply_len, unsigned timeout_ms)
{
    uint64_t timeout_ns = (uint64_t)timeout_ms * 1000000ULL;

    if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                     NULL, &timeout_ns, NULL) == -1)
        return -1;
    if (MsgSend(coid, req, req_len, reply, reply_len) == -1)
        return -1;
    return 0;
}

int lc_send(int coid, const lc_req_t *req, lc_reply_t *reply, unsigned timeout_ms)
{
    memset(reply, 0, sizeof *reply);

    if (lc_send_raw(coid, req, sizeof *req, reply, sizeof *reply, timeout_ms) == -1) {
        int e = errno;
        reply->status = LC_NO_GO;
        reply->reason = (e == ETIMEDOUT) ? LC_R_TIMEOUT : LC_R_COMM;
        errno = e;
        return -1;
    }
    return 0;
}

const char *lc_check_name(int chk)
{
    static const char *const names[LC_NUM_CHECKS] = {
        "WEATHER", "PROPULSION", "RANGE", "GROUND", "WINDOW", "CREW"
    };
    return (chk >= 0 && chk < LC_NUM_CHECKS) ? names[chk] : "?";
}

const char *lc_check_server(int chk)
{
    static const char *const names[LC_NUM_CHECKS] = {
        LC_NAME_WX_MON, LC_NAME_PROP_MON, LC_NAME_RANGE_MON,
        LC_NAME_GND_MON, LC_NAME_WINDOW_MON, LC_NAME_CREW_MON
    };
    return (chk >= 0 && chk < LC_NUM_CHECKS) ? names[chk] : "?";
}

char *lc_fmt_tminus(double t, char *buf, size_t n)
{
    char sign = (t < 0.5) ? '-' : '+';   /* T-0 shows as T-00:00:00 */
    long s = (long)(t < 0 ? -t + 0.5 : t + 0.5);   /* round to whole seconds */
    snprintf(buf, n, "T%c%02ld:%02ld:%02ld", sign, s / 3600, (s / 60) % 60, s % 60);
    return buf;
}

int lc_subscribe(int coid, int my_chid, unsigned timeout_ms)
{
    lc_req_t   q = { .type = LC_SUBSCRIBE, .value = my_chid };
    lc_reply_t r;
    if (lc_send(coid, &q, &r, timeout_ms) == -1 || r.status != LC_ACK)
        return -1;
    return 0;
}

uint64_t lc_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

double lc_cycles_to_us(uint64_t cycles)
{
    return (double)cycles * 1e6 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;
}

const char *lc_status_str(int s)
{
    switch (s) {
    case LC_GO:    return "GO";
    case LC_NO_GO: return "NO_GO";
    case LC_NA:    return "N/A";
    case LC_ACK:   return "ACK";
    case LC_ERR:   return "ERROR";
    case LC_SKIP:  return "SKIP";
    default:       return "?";
    }
}

const char *lc_reason_str(int r)
{
    switch (r) {
    case LC_R_NONE:             return "all checks nominal";
    case LC_R_TIMEOUT:          return "no reply before deadline";
    case LC_R_COMM:             return "communication failure";

    case LC_R_WX_WIND:          return "surface wind too high";
    case LC_R_WX_SHEAR:         return "upper-level wind shear";
    case LC_R_WX_LIGHTNING:     return "lightning within 10 nmi / 30 min";
    case LC_R_WX_CEILING:       return "cloud ceiling too low";
    case LC_R_WX_ANVIL:         return "anvil cloud nearby";
    case LC_R_WX_PRECIP:        return "precipitation at pad";
    case LC_R_WX_TEMP:          return "air temperature out of range";

    case LC_R_FUEL_LOAD:        return "fuel load out of tolerance";
    case LC_R_LOX_LOAD:         return "LOX load out of tolerance";
    case LC_R_FUEL_TANK_PRESS:  return "fuel tank pressure out of band";
    case LC_R_LOX_TANK_PRESS:   return "LOX tank pressure out of band";
    case LC_R_LOX_TEMP:         return "LOX temperature out of band";
    case LC_R_CHILLDOWN:        return "engine chill-down not complete";
    case LC_R_TVC:              return "TVC self-test failed";
    case LC_R_TEMP_ENGINE:      return "engine temperature";
    case LC_R_TEMP_TURBOPUMP:   return "turbopump temperature";
    case LC_R_TEMP_AVIONICS:    return "avionics bay temperature";
    case LC_R_TEMP_BATTERY:     return "battery temperature";

    case LC_R_FTS_NOT_ARMED:    return "FTS not armed";
    case LC_R_FTS_SELFTEST:     return "FTS self-test failed";
    case LC_R_FTS_BATTERY:      return "FTS battery low";
    case LC_R_FTS_RX_MARGIN:    return "FTS receiver margin low";
    case LC_R_AIRSPACE:         return "aircraft in restricted airspace";
    case LC_R_MARITIME:         return "vessel in exclusion zone";
    case LC_R_RADARS:           return "not enough radars tracking";

    case LC_R_LINK_MARGIN:      return "telemetry link margin low";
    case LC_R_FRAME_LOSS:       return "telemetry frame loss high";
    case LC_R_TRACKING:         return "not enough tracking stations";
    case LC_R_GROUND_POWER:     return "ground power off";
    case LC_R_UPS:              return "UPS offline";
    case LC_R_RECORDER:         return "flight recorder not running";
    case LC_R_HEARTBEAT:        return "process heartbeat missing";

    case LC_R_OUTSIDE_WINDOW:   return "T-0 outside launch window";
    case LC_R_TARGET_CRC:       return "guidance target CRC mismatch";
    case LC_R_INSERTION_APOGEE: return "predicted apogee error too large";
    case LC_R_INSERTION_INCL:   return "predicted inclination error too large";
    case LC_R_COLA_BLACKOUT:    return "collision-avoidance blackout";

    case LC_R_CABIN_PRESS:      return "cabin pressure out of range";
    case LC_R_O2:               return "O2 concentration out of range";
    case LC_R_CO2:              return "CO2 too high";
    case LC_R_HATCH:            return "hatch not sealed";
    case LC_R_ACCESS_ARM:       return "crew access arm not retracted";
    case LC_R_LAS:              return "launch abort system not armed";
    case LC_R_CREW_COMM:        return "crew comm check failed";

    case LC_R_ENGINE_CHAMBER:   return "engine chamber pressure low";
    case LC_R_CORRIDOR:         return "vehicle outside safety corridor";
    case LC_R_ORBIT_NOT_ACHIEVED: return "orbit not achieved";
    case LC_R_FAIRING_ALT:      return "too low for fairing separation";
    case LC_R_WRONG_STATE:      return "command not valid in this state";
    case LC_R_OPERATOR:         return "operator command";
    default:                    return "unknown reason";
    }
}

const char *lc_proc_name(int id)
{
    static const char *const names[LC_ID_COUNT] = {
        "none", "telemetry_rm", "sensor_sim", "health_mon", "wx_mon",
        "prop_mon", "range_mon", "gnd_mon", "window_mon", "crew_mon",
        "propulsion", "staging", "gnc", "flight_director",
        "ground_console", "fault_injector"
    };
    return (id >= 0 && id < LC_ID_COUNT) ? names[id] : "?";
}

const char *lc_phase_str(int p)
{
    static const char *const names[LC_PH_COUNT] = {
        "IDLE", "PRELAUNCH", "TERMINAL_COUNT", "AUTO_SEQUENCE", "IGNITION",
        "LIFTOFF", "MAX_Q", "MECO", "STAGE_SEP", "STAGE2_IGNITION",
        "FAIRING_SEP", "SECO", "ORBIT_INSERTION", "PAYLOAD_DEPLOY",
        "HOLD", "ABORT", "SCRUB"
    };
    return (p >= 0 && p < LC_PH_COUNT) ? names[p] : "?";
}

int lc_phase_from_str(const char *s)
{
    for (int p = 0; p < LC_PH_COUNT; p++)
        if (strcasecmp(s, lc_phase_str(p)) == 0)
            return p;
    return -1;
}

const char *lc_event_str(int ev)
{
    switch (ev) {
    case LC_EV_IGNITION:    return "IGNITION";
    case LC_EV_SHUTDOWN:    return "ENGINE SHUTDOWN";
    case LC_EV_MECO:        return "MECO";
    case LC_EV_SECO:        return "SECO";
    case LC_EV_DEPLETION:   return "PROPELLANT DEPLETION";
    case LC_EV_STAGE_SEP:   return "STAGE SEPARATION";
    case LC_EV_FAIRING_SEP: return "FAIRING SEPARATION";
    case LC_EV_PAYLOAD_SEP: return "PAYLOAD SEPARATION";
    default:                return "?";
    }
}

const char *lc_zone_str(int z)
{
    static const char *const names[LC_ZONE_COUNT] = {
        "engine", "turbopump", "avionics", "battery"
    };
    return (z >= 0 && z < LC_ZONE_COUNT) ? names[z] : "?";
}

const char *lc_temp_level_str(int l)
{
    switch (l) {
    case LC_TL_NORMAL:   return "NORMAL";
    case LC_TL_WARNING:  return "WARNING";
    case LC_TL_CAUTION:  return "CAUTION";
    case LC_TL_CRITICAL: return "CRITICAL";
    default:             return "?";
    }
}
