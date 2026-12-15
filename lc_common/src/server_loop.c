/*
 * server_loop.c - Generic QNX server: name_attach + MsgReceive loop.
 *
 * Every lc_ server uses this. It handles the QNX housekeeping
 * (name_open handshake, disconnect pulses, system messages) and the two
 * messages every server supports (LC_PING, LC_SUBSCRIBE), then hands
 * our own messages and pulses to the program's callbacks.
 *
 * Subscriptions: a HIGHER process (flight director, ground console)
 * sends LC_SUBSCRIBE with its own channel id. The server then attaches
 * a connection to that channel (ConnectAttach never blocks) and can push
 * alerts UP with non-blocking pulses -> no deadlock possible.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "lc_common.h"

#define LC_MAX_SUBS 8

typedef struct {
    pid_t pid;
    int   coid;     /* -1 = free slot */
} lc_sub_t;

struct lc_server {
    name_attach_t *att;
    const char    *name;
    int            self_coid;
    volatile int   running;
    lc_sub_t       subs[LC_MAX_SUBS];
};

lc_server_t *lc_server_create(const char *name)
{
    lc_server_t *s = calloc(1, sizeof *s);
    if (s == NULL)
        return NULL;

    s->name = name;
    for (int i = 0; i < LC_MAX_SUBS; i++)
        s->subs[i].coid = -1;

    s->att = name_attach(NULL, name, 0);
    if (s->att == NULL) {
        fprintf(stderr, "[%s] name_attach failed: %s (already running?)\n",
                name, strerror(errno));
        free(s);
        return NULL;
    }

    /* connection to our own channel, so our timers can pulse us */
    s->self_coid = ConnectAttach(0, 0, s->att->chid, _NTO_SIDE_CHANNEL, 0);
    if (s->self_coid == -1) {
        fprintf(stderr, "[%s] ConnectAttach(self) failed: %s\n", name, strerror(errno));
        name_detach(s->att, 0);
        free(s);
        return NULL;
    }

    s->running = 1;
    return s;
}

int lc_server_chid(const lc_server_t *srv)      { return srv->att->chid; }
int lc_server_self_coid(const lc_server_t *srv) { return srv->self_coid; }
void lc_server_stop(lc_server_t *srv)           { srv->running = 0; }

int lc_reply(int rcvid, const lc_reply_t *r)
{
    return MsgReply(rcvid, EOK, r, sizeof *r);
}

static void handle_subscribe(lc_server_t *srv, int rcvid, const lc_req_t *req,
                             const struct _msg_info *info)
{
    lc_reply_t r = { .status = LC_ACK };
    int slot = -1;

    /* same process subscribing again replaces its old entry */
    for (int i = 0; i < LC_MAX_SUBS; i++) {
        if (srv->subs[i].coid != -1 && srv->subs[i].pid == info->pid) {
            ConnectDetach(srv->subs[i].coid);
            srv->subs[i].coid = -1;
            slot = i;
            break;
        }
    }
    for (int i = 0; slot == -1 && i < LC_MAX_SUBS; i++)
        if (srv->subs[i].coid == -1)
            slot = i;

    if (slot == -1) {
        r.status = LC_ERR;
        lc_reply(rcvid, &r);
        return;
    }

    int coid = ConnectAttach(0, info->pid, req->value, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        fprintf(stderr, "[%s] subscribe from pid %d failed: %s\n",
                srv->name, (int)info->pid, strerror(errno));
        r.status = LC_ERR;
    } else {
        srv->subs[slot].pid  = info->pid;
        srv->subs[slot].coid = coid;
        printf("[%s] pid %d subscribed to alerts\n", srv->name, (int)info->pid);
    }
    lc_reply(rcvid, &r);
}

int lc_server_notify(lc_server_t *srv, int code, int32_t value)
{
    int delivered = 0;
    for (int i = 0; i < LC_MAX_SUBS; i++) {
        if (srv->subs[i].coid == -1)
            continue;
        if (MsgSendPulse(srv->subs[i].coid, -1, code, value) == -1) {
            /* subscriber has exited: drop it */
            ConnectDetach(srv->subs[i].coid);
            srv->subs[i].coid = -1;
        } else {
            delivered++;
        }
    }
    return delivered;
}

int lc_server_run(lc_server_t *srv, lc_msg_fn on_msg, lc_pulse_fn on_pulse, void *ctx)
{
    union {
        uint16_t       type;
        struct _pulse  pulse;
        lc_req_t       req;
        char           raw[256];
    } m;
    struct _msg_info info;

    while (srv->running) {
        int rcvid = MsgReceive(srv->att->chid, &m, sizeof m, &info);

        if (rcvid == -1) {
            if (errno == EINTR)
                continue;
            fprintf(stderr, "[%s] MsgReceive failed: %s\n", srv->name, strerror(errno));
            return -1;
        }

        /* ---- pulses ---- */
        if (rcvid == 0) {
            switch (m.pulse.code) {
            case _PULSE_CODE_DISCONNECT:
                /* a client closed its connection: release the server side */
                ConnectDetach(m.pulse.scoid);
                break;
            case _PULSE_CODE_UNBLOCK:
                /* a client's timeout fired while waiting for our reply */
                MsgError(m.pulse.value.sival_int, ETIMEDOUT);
                break;
            default:
                if (m.pulse.code >= _PULSE_CODE_MINAVAIL && on_pulse != NULL)
                    on_pulse(srv, &m.pulse, ctx);
                break;
            }
            continue;
        }

        /* ---- QNX system messages ---- */
        if (m.type == _IO_CONNECT) {        /* handshake from name_open() */
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (m.type > _IO_BASE && m.type <= _IO_MAX) {
            MsgError(rcvid, ENOSYS);        /* read/write/etc: not supported */
            continue;
        }

        /* ---- our messages ---- */
        if (info.msglen < sizeof(lc_req_t)) {
            MsgError(rcvid, EBADMSG);
            continue;
        }

        if (m.req.type == LC_PING) {
            lc_reply_t r = { .status = LC_ACK };
            lc_reply(rcvid, &r);
        } else if (m.req.type == LC_SUBSCRIBE) {
            handle_subscribe(srv, rcvid, &m.req, &info);
        } else if (on_msg != NULL) {
            on_msg(srv, rcvid, &m.req, ctx);
        } else {
            MsgError(rcvid, ENOSYS);
        }
    }
    return 0;
}

void lc_server_destroy(lc_server_t *srv)
{
    if (srv == NULL)
        return;
    for (int i = 0; i < LC_MAX_SUBS; i++)
        if (srv->subs[i].coid != -1)
            ConnectDetach(srv->subs[i].coid);
    ConnectDetach(srv->self_coid);
    name_detach(srv->att, 0);
    free(srv);
}
