/*
 * shm_util.c - Create / attach the shared-memory state vector.
 *
 * The first process to call lc_state_attach(1) creates the object,
 * initialises a process-shared mutex and nominal default values, and
 * finally sets the magic number. Everyone else waits for the magic
 * number, so nobody reads a half-initialised object.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>

#include "lc_common.h"

void lc_state_defaults(lc_data_t *d)
{
    memset(d, 0, sizeof *d);

    d->mission_time_s = -3600.0;          /* T-60 min */
    d->phase          = LC_PH_IDLE;

    /* vehicle on the pad (masses match sensor_sim defaults) */
    d->veh.stage            = 1;
    d->veh.fairing_attached = 1;
    d->veh.payload_attached = 1;
    d->veh.prop1_kg         = 400000.0f;
    d->veh.prop2_kg         = 110000.0f;
    d->veh.mass_kg          = 25000.0 + 400000.0 + 4000.0 + 110000.0 + 1900.0 + 5000.0;
    d->veh.pitch_deg        = 90.0f;
    d->veh.pitch_cmd_deg    = 90.0f;

    d->prop.fuel_load_pct   = 100.0f;
    d->prop.lox_load_pct    = 100.0f;
    d->prop.fuel_tank_kpa   = 350.0f;
    d->prop.lox_tank_kpa    = 350.0f;
    d->prop.lox_temp_c      = -195.0f;
    d->prop.chilldown_done  = 1;
    d->prop.tvc_selftest_ok = 1;

    d->temp_c[LC_ZONE_ENGINE]    = 25.0f;
    d->temp_c[LC_ZONE_TURBOPUMP] = 25.0f;
    d->temp_c[LC_ZONE_AVIONICS]  = 35.0f;
    d->temp_c[LC_ZONE_BATTERY]   = 28.0f;

    d->wx.surface_wind_kt  = 12.0f;
    d->wx.shear_index      = 0.3f;
    d->wx.lightning_nmi    = 99.0f;
    d->wx.min_since_strike = 999.0f;
    d->wx.ceiling_ft       = 12000.0f;
    d->wx.air_temp_c       = 27.0f;

    d->range.fts_armed        = 1;
    d->range.fts_selftest_ok  = 1;
    d->range.fts_battery_pct  = 100.0f;
    d->range.fts_rx_margin_db = 20.0f;
    d->range.radars_tracking  = 3;

    d->gnd.link_margin_db   = 12.0f;
    d->gnd.frame_loss_pct   = 0.01f;
    d->gnd.stations_locked  = 3;
    d->gnd.ground_power     = 1;
    d->gnd.ups_online       = 1;
    d->gnd.recorder_running = 1;

    d->win.window_open_s   = -300.0;      /* T-0 may move from -5 min ... +15 min */
    d->win.window_close_s  =  900.0;
    d->win.slip_s          =  0.0;
    d->win.targets_crc_ok  = 1;

    d->crew.cabin_kpa = 101.3f;
    d->crew.o2_pct    = 20.9f;
    d->crew.co2_pct   = 0.04f;
    d->crew.crewed    = 0;                /* satellite mission by default */
    d->crew.hatch_sealed         = 1;     /* nominal if a crewed profile is chosen */
    d->crew.access_arm_retracted = 1;
    d->crew.las_armed            = 1;
    d->crew.comm_ok              = 1;
}

lc_state_t *lc_state_attach(int create_if_missing)
{
    int fd = -1, created = 0;

    if (create_if_missing) {
        fd = shm_open(LC_SHM_NAME, O_RDWR | O_CREAT | O_EXCL, 0666);
        if (fd != -1)
            created = 1;
        else if (errno != EEXIST) {
            fprintf(stderr, "shm_open(create) failed: %s\n", strerror(errno));
            return NULL;
        }
    }
    if (fd == -1) {
        fd = shm_open(LC_SHM_NAME, O_RDWR, 0);
        if (fd == -1) {
            fprintf(stderr, "shm_open(%s) failed: %s\n", LC_SHM_NAME, strerror(errno));
            return NULL;
        }
    }

    if (created) {
        if (ftruncate(fd, sizeof(lc_state_t)) == -1) {
            fprintf(stderr, "ftruncate failed: %s\n", strerror(errno));
            close(fd);
            shm_unlink(LC_SHM_NAME);
            return NULL;
        }
    } else {
        /* wait (max 1 s) for the creator to size the object */
        struct stat st;
        int i;
        for (i = 0; i < 100; i++) {
            if (fstat(fd, &st) == 0 && st.st_size > 0) {
                if (st.st_size != (off_t)sizeof(lc_state_t)) {
                    fprintf(stderr, "shared state has the wrong size (left over from an "
                                    "older build).\nRun on the target:  rm /dev/shmem%s\n",
                            LC_SHM_NAME);
                    close(fd);
                    return NULL;
                }
                break;
            }
            usleep(10000);
        }
        if (i == 100) {
            fprintf(stderr, "shared state never became ready\n");
            close(fd);
            return NULL;
        }
    }

    void *p = mmap(NULL, sizeof(lc_state_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) {
        fprintf(stderr, "mmap failed: %s\n", strerror(errno));
        return NULL;
    }

    lc_state_t *s = p;

    if (created) {
        pthread_mutexattr_t a;
        pthread_mutexattr_init(&a);
        pthread_mutexattr_setpshared(&a, PTHREAD_PROCESS_SHARED);
        pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
        pthread_mutex_init(&s->lock, &a);
        pthread_mutexattr_destroy(&a);

        lc_state_defaults(&s->d);
        __sync_synchronize();               /* data visible before magic */
        s->magic = LC_STATE_MAGIC;
    } else {
        for (int i = 0; i < 100 && s->magic != LC_STATE_MAGIC; i++)
            usleep(10000);
        if (s->magic != LC_STATE_MAGIC) {
            fprintf(stderr, "shared state not initialised\n");
            munmap(s, sizeof *s);
            return NULL;
        }
    }
    return s;
}

void lc_state_detach(lc_state_t *s)
{
    if (s != NULL)
        munmap(s, sizeof *s);
}

void lc_state_remove(void)
{
    shm_unlink(LC_SHM_NAME);
}

void lc_state_lock(lc_state_t *s)   { pthread_mutex_lock(&s->lock); }
void lc_state_unlock(lc_state_t *s) { pthread_mutex_unlock(&s->lock); }

void lc_state_snapshot(lc_state_t *s, lc_data_t *out)
{
    pthread_mutex_lock(&s->lock);
    *out = s->d;
    pthread_mutex_unlock(&s->lock);
}
