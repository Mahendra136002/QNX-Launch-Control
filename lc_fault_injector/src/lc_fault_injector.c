/*
 * lc_fault_injector.c - Change values in the shared state to test checks.
 *
 * Writes the shared state directly (under its mutex). sensor_sim only
 * simulates engines/temperatures while they are running, so values set on
 * the pad stay until you change them back.
 *
 * Commands:
 *   list                         show all fields and current values
 *   set  <field> <value>         set a field
 *   ramp <field> <target> <sec>  change a field smoothly (20 Hz)
 *   wait <sec>                   pause (useful in scenario files)
 *   waitphase <PHASE>            wait until the flight director reaches a phase
 *   echo <text>                  print a line (scenario files)
 *   reset                        restore nominal defaults (pad values only)
 *   q                            quit
 *
 * Usage:
 *   lc_fault_injector                    interactive
 *   lc_fault_injector scenario.scn       run a scenario file, then exit
 *
 * Example overheat test:   ramp t_turbopump 750 5
 */
#include <stddef.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "lc_common.h"

typedef enum { F_FLOAT, F_U8, F_I32 } ftype_t;

typedef struct {
    const char *name;
    size_t      off;
    ftype_t     type;
} field_t;

#define FLD(n, member, t) { n, offsetof(lc_data_t, member), t }

static const field_t fields[] = {
    FLD("fuel_load",      prop.fuel_load_pct,          F_FLOAT),
    FLD("lox_load",       prop.lox_load_pct,           F_FLOAT),
    FLD("fuel_tank_kpa",  prop.fuel_tank_kpa,          F_FLOAT),
    FLD("lox_tank_kpa",   prop.lox_tank_kpa,           F_FLOAT),
    FLD("lox_temp",       prop.lox_temp_c,             F_FLOAT),
    FLD("chilldown",      prop.chilldown_done,         F_U8),
    FLD("tvc_ok",         prop.tvc_selftest_ok,        F_U8),
    FLD("engine_fault",   prop.engine_fault,           F_U8),
    FLD("t_engine",       temp_c[LC_ZONE_ENGINE],      F_FLOAT),
    FLD("t_turbopump",    temp_c[LC_ZONE_TURBOPUMP],   F_FLOAT),
    FLD("t_avionics",     temp_c[LC_ZONE_AVIONICS],    F_FLOAT),
    FLD("t_battery",      temp_c[LC_ZONE_BATTERY],     F_FLOAT),
    FLD("wind_kt",        wx.surface_wind_kt,          F_FLOAT),
    FLD("shear",          wx.shear_index,              F_FLOAT),
    FLD("lightning_nmi",  wx.lightning_nmi,            F_FLOAT),
    FLD("strike_min_ago", wx.min_since_strike,         F_FLOAT),
    FLD("ceiling_ft",     wx.ceiling_ft,               F_FLOAT),
    FLD("anvil",          wx.anvil_nearby,             F_U8),
    FLD("precip",         wx.precip,                   F_U8),
    FLD("air_temp",       wx.air_temp_c,               F_FLOAT),
    FLD("fts_armed",      range.fts_armed,             F_U8),
    FLD("fts_battery",    range.fts_battery_pct,       F_FLOAT),
    FLD("fts_rx_db",      range.fts_rx_margin_db,      F_FLOAT),
    FLD("aircraft",       range.aircraft_in_zone,      F_I32),
    FLD("vessels",        range.vessels_in_zone,       F_I32),
    FLD("radars",         range.radars_tracking,       F_I32),
    FLD("corridor",       range.corridor_violation,    F_U8),
    FLD("link_margin_db", gnd.link_margin_db,          F_FLOAT),
    FLD("frame_loss",     gnd.frame_loss_pct,          F_FLOAT),
    FLD("stations",       gnd.stations_locked,         F_I32),
    FLD("ground_power",   gnd.ground_power,            F_U8),
    FLD("recorder",       gnd.recorder_running,        F_U8),
    FLD("target_crc_ok",  win.targets_crc_ok,          F_U8),
    FLD("apogee_err_km",  win.pred_apogee_err_km,      F_FLOAT),
    FLD("cola_blackout",  win.in_cola_blackout,        F_U8),
    FLD("crewed",         crew.crewed,                 F_U8),
    FLD("cabin_kpa",      crew.cabin_kpa,              F_FLOAT),
    FLD("o2_pct",         crew.o2_pct,                 F_FLOAT),
    FLD("co2_pct",        crew.co2_pct,                F_FLOAT),
    FLD("hatch_sealed",   crew.hatch_sealed,           F_U8),
    FLD("las_armed",      crew.las_armed,              F_U8),
};
#define NFIELDS (sizeof fields / sizeof fields[0])

static lc_state_t *st;

static const field_t *find_field(const char *name)
{
    for (size_t i = 0; i < NFIELDS; i++)
        if (strcmp(fields[i].name, name) == 0)
            return &fields[i];
    return NULL;
}

static double get_val(const lc_data_t *d, const field_t *f)
{
    const char *p = (const char *)d + f->off;
    switch (f->type) {
    case F_FLOAT: return *(const float *)p;
    case F_U8:    return *(const uint8_t *)p;
    case F_I32:   return *(const int32_t *)p;
    }
    return 0;
}

static void set_val(const field_t *f, double v)
{
    lc_state_lock(st);
    char *p = (char *)&st->d + f->off;
    switch (f->type) {
    case F_FLOAT: *(float *)p   = (float)v;   break;
    case F_U8:    *(uint8_t *)p = (uint8_t)v; break;
    case F_I32:   *(int32_t *)p = (int32_t)v; break;
    }
    st->d.update_seq++;
    lc_state_unlock(st);
}

static void cmd_list(void)
{
    lc_data_t d;
    lc_state_snapshot(st, &d);
    for (size_t i = 0; i < NFIELDS; i++)
        printf("  %-15s %10.2f\n", fields[i].name, get_val(&d, &fields[i]));
}

static void cmd_ramp(const field_t *f, double target, double secs)
{
    const int hz = 20;
    int steps = (int)(secs * hz);
    if (steps < 1)
        steps = 1;

    lc_data_t d;
    lc_state_snapshot(st, &d);
    double start = get_val(&d, f);

    for (int i = 1; i <= steps; i++) {
        double v = start + (target - start) * i / steps;
        set_val(f, v);
        if (i % hz == 0 || i == steps)
            printf("  %s = %.1f\n", f->name, v);
        usleep(1000000 / hz);
    }
}

/* restore nominal PAD values, but keep what the director, sensor_sim
 * and actuators own (clock, phase, vehicle, engines, board) */
static void cmd_reset(void)
{
    lc_data_t nominal;
    lc_state_defaults(&nominal);
    lc_state_lock(st);
    lc_data_t *d = &st->d;
    d->prop.fuel_load_pct   = nominal.prop.fuel_load_pct;
    d->prop.lox_load_pct    = nominal.prop.lox_load_pct;
    d->prop.fuel_tank_kpa   = nominal.prop.fuel_tank_kpa;
    d->prop.lox_tank_kpa    = nominal.prop.lox_tank_kpa;
    d->prop.lox_temp_c      = nominal.prop.lox_temp_c;
    d->prop.chilldown_done  = 1;
    d->prop.tvc_selftest_ok = 1;
    d->prop.engine_fault    = 0;
    memcpy(d->temp_c, nominal.temp_c, sizeof d->temp_c);
    d->wx    = nominal.wx;
    d->range = nominal.range;
    d->gnd   = nominal.gnd;
    d->win.targets_crc_ok     = 1;
    d->win.in_cola_blackout   = 0;
    d->win.pred_apogee_err_km = 0.0f;
    d->win.pred_incl_err_deg  = 0.0f;
    uint8_t crewed = d->crew.crewed;
    d->crew = nominal.crew;
    d->crew.crewed = crewed;
    d->update_seq++;
    lc_state_unlock(st);
    printf("  nominal pad values restored\n");
}

static void cmd_waitphase(const char *name)
{
    int ph = lc_phase_from_str(name);
    if (ph < 0) {
        printf("  unknown phase '%s'\n", name);
        return;
    }
    printf("  waiting for phase %s ...\n", lc_phase_str(ph));
    fflush(stdout);
    for (;;) {
        lc_data_t d;
        lc_state_snapshot(st, &d);
        if (d.phase == ph)
            break;
        usleep(50000);
    }
    printf("  phase %s reached\n", lc_phase_str(ph));
}

/* returns 0 to continue, 1 to quit */
static int execute(char *line)
{
    char cmd[16], name[32];
    double a, b;
    char *nl = strpbrk(line, "\r\n");
    if (nl) *nl = '\0';

    int n = sscanf(line, "%15s %31s %lf %lf", cmd, name, &a, &b);
    if (n <= 0 || cmd[0] == '#')
        return 0;

    if (strcmp(cmd, "q") == 0 || strcmp(cmd, "quit") == 0) {
        return 1;
    } else if (strcmp(cmd, "list") == 0) {
        cmd_list();
    } else if (strcmp(cmd, "reset") == 0) {
        cmd_reset();
    } else if (strcmp(cmd, "echo") == 0) {
        const char *txt = strchr(line, ' ');
        printf("  %s\n", txt ? txt + 1 : "");
    } else if (strcmp(cmd, "wait") == 0 && n >= 2) {
        double secs = atof(name);
        printf("  waiting %.1f s\n", secs);
        fflush(stdout);
        usleep((useconds_t)(secs * 1e6));
    } else if (strcmp(cmd, "waitphase") == 0 && n >= 2) {
        cmd_waitphase(name);
    } else if (strcmp(cmd, "set") == 0 && n == 3) {
        const field_t *f = find_field(name);
        if (f) { set_val(f, a); printf("  %s = %.2f\n", name, a); }
        else     printf("  unknown field '%s' (try: list)\n", name);
    } else if (strcmp(cmd, "ramp") == 0 && n == 4) {
        const field_t *f = find_field(name);
        if (f) cmd_ramp(f, a, b);
        else   printf("  unknown field '%s' (try: list)\n", name);
    } else {
        printf("  usage: list | set <f> <v> | ramp <f> <target> <sec> | wait <sec> |\n"
               "         waitphase <PHASE> | echo <text> | reset | q\n");
    }
    fflush(stdout);
    return 0;
}

int main(int argc, char *argv[])
{
    st = lc_state_attach(1);
    if (st == NULL)
        return EXIT_FAILURE;

    char line[160];

    if (argc > 1) {                         /* scenario file */
        FILE *f = fopen(argv[1], "r");
        if (f == NULL) {
            perror(argv[1]);
            return EXIT_FAILURE;
        }
        printf("Running scenario %s\n", argv[1]);
        while (fgets(line, sizeof line, f) != NULL) {
            if (line[0] != '#' && line[0] != '\n')
                printf("scenario> %s", line);
            if (execute(line))
                break;
        }
        fclose(f);
        printf("Scenario finished\n");
        lc_state_detach(st);
        return EXIT_SUCCESS;
    }

    printf("Fault injector ready. Type 'list' to see fields, 'q' to quit.\n");
    for (;;) {
        printf("inject> ");
        fflush(stdout);
        if (fgets(line, sizeof line, stdin) == NULL || execute(line))
            break;
    }
    lc_state_detach(st);
    return EXIT_SUCCESS;
}
