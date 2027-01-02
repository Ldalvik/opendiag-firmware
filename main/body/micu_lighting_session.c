/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_lighting_internal.h"

#include "kline_codec.h"
#include "micu_internal.h"

/* FT_303_02 creates a new logical link. Discovery VIDs cannot select its EV.
 * On a change to RELAY the entry link is only the parent. */
static micu_status_t factory(micu_session_t *s, uint8_t address,
                             micu_lighting_result_t *out) {
    micu_identity_t id = {.address = address, .has_vid = true};
    micu_status_t status = micu_read(s, address, MICU_ID_LOCAL, id.vid, NULL);
    if (status != MICU_OK && (status != MICU_REJECTED || s->service_failed))
        return status;
    if (address != out->route.target)
        return MICU_OK;
    if (status != MICU_OK || micu_lookup(MICU_COUNTED, &id, &out->binding) !=
                                 MICU_VARIANT_SELECTED) {
        out->outcome = "unmatched_function_vid";
        return MICU_BAD_IDENTITY;
    }
    return MICU_OK;
}

static micu_status_t enter(micu_session_t *s, micu_lighting_result_t *out) {
    if (s->result.family == MICU_CLASSIC)
        return micu_wake(s, !s->result.slow);
    uint8_t gateway = s->result.gateway;
    micu_status_t status = factory(s, gateway, out);
    if (status != MICU_OK)
        return status;
    /* The VIS default is Fast init even after slow discovery. The entry
     * helper returns normally on a completed negative. Never infer this
     * from silence or an incomplete service. No second start on RELAY. */
    status = micu_wake(s, true);
    if (status != MICU_OK && (status != MICU_REJECTED || s->service_failed))
        return status;
    return gateway == out->route.target ? MICU_OK
                                        : factory(s, out->route.target, out);
}

typedef struct {
    micu_session_t *session;
    micu_lighting_result_t *out;
    micu_lighting_wait_t wait;
} lighting_t;

typedef struct {
    bool retry, cleanup;
    uint8_t nrc;
} reply_t;

static uint32_t maintenance(const lighting_t *lamp) {
    const micu_result_t *scan = &lamp->session->result;
    /* A classic child does not establish KEEP_AWAKE_TARGET. Slow
     * counted detection has no confirmed enable step. */
    if (scan->family == MICU_COUNTED)
        return scan->slow ? 0 : 2000;
    return scan->gateway == lamp->out->route.target ? 2500 : 0;
}

/* A terminal packet is provisional until the same channel settles. A
 * second final invalidates the first, even when the two agree. Up to
 * eight correlated extras can still leave a clean path for one release.
 * Unrelated data, a damaged frame or pending after a final cannot. */
static micu_status_t receipt(const lighting_t *lamp, bool stop,
                             reply_t *reply) {
    const micu_session_t *s = lamp->session;
    const micu_io_t *io = s->io;
    const micu_lighting_route_t *route = &lamp->out->route;
    bool counted = s->result.family == MICU_COUNTED;
    /* Classic DRL retains the ordinary window. Only the other exterior
     * commands opt into the longer direct VKWP read. */
    uint32_t window_ms = counted ? 1500 : route->light == MICU_DRL ? 650 : 1100;
    uint32_t deadline = window_ms * 1000u, limit = deadline, last = 0;
    micu_window_t window = stop ? MICU_WINDOW_WIRE : MICU_WINDOW_ACTIVATION;
    unsigned finals = 0;
    uint8_t sid = stop ? 0x20 : 0x30;
    micu_status_t result = MICU_IO_ERROR;
    for (;;) {
        micu_frame_t frame = {0};
        micu_rx_t rx =
            finals ? lamp->wait(io->ctx, route, deadline,
                                deadline ? 0 : maintenance(lamp), &frame)
                   : io->receive(io->ctx, window, deadline, &frame);
        uint32_t at = micu_wire_time(frame.elapsed_us);
        if (rx == MICU_RX_CANCELLED)
            return MICU_CANCELLED;
        if (rx == MICU_RX_WINDOW_END && !frame.len &&
            (!deadline || at >= deadline)) {
            if (finals == 1) {
                reply->retry = !counted && result == MICU_REJECTED &&
                               !micu_classic_terminal(reply->nrc);
                return result;
            }
            reply->cleanup = !stop;
            return MICU_IO_ERROR;
        }
        if (rx != MICU_RX_FRAME || at < last || (limit && at >= limit) ||
            (!counted && !finals && deadline == 2000000 && at == last))
            return MICU_IO_ERROR;
        size_t len;
        const uint8_t *p = micu_payload(&frame, route->target, &len);
        if (!p)
            return MICU_BAD_FRAME;
        last = at;
        /* Counted consumes pending before matching the service. It keeps
         * the original TX outstanding and reloads P2* from this receipt. */
        if (!finals && len == 3 && p[0] == KLINE_SVC_NEG_RESP &&
            p[2] == KLINE_NRC_RESPONSE_PENDING && (counted || p[1] == sid)) {
            if (at > UINT32_MAX - MICU_P2_STAR_US)
                return MICU_IO_ERROR;
            limit = deadline = counted ? at + MICU_P2_STAR_US : 2000000;
            continue;
        }
        if (stop && (p[0] == 0x70 ||
                     (len >= 2 && p[0] == KLINE_SVC_NEG_RESP && p[1] == 0x30)))
            lamp->out->start_state = MICU_LIGHT_UNCERTAIN;
        if (p[0] == KLINE_SVC_NEG_RESP) {
            if (len != 3 || p[1] != sid || p[2] == KLINE_NRC_RESPONSE_PENDING)
                return MICU_BAD_FRAME;
            result = MICU_REJECTED;
            reply->nrc = p[2];
        } else {
            if (p[0] != sid + 0x40 || (counted && len != (stop ? 1 : 2)) ||
                (!stop && (len < 2 || p[1] != route->local_id)))
                return MICU_BAD_FRAME;
            result = MICU_OK;
        }
        if (++finals > 9)
            return MICU_BAD_FRAME;
        if (!stop && finals == 1 && result == MICU_OK) {
            limit = deadline = 0; /* Operator dialog, no programmed hold. */
        } else if (!stop && finals == 2) {
            /* Only the first extra shortens the wait. Do not renew it
             * on each packet or extend the original negative window. */
            uint32_t gap = counted ? 20000 : 55000;
            if (at > UINT32_MAX - gap)
                return MICU_IO_ERROR;
            if (!limit)
                limit = at + gap;
            deadline = limit - at < gap ? limit : at + gap;
        }
    }
}

typedef enum { START_LAMP, RELEASE_LAMP, CLEANUP_ONLY } operation_t;

static micu_status_t action(const lighting_t *lamp, operation_t op,
                            reply_t *reply) {
    const micu_io_t *io = lamp->session->io;
    micu_lighting_result_t *out = lamp->out;
    bool stop = op != START_LAMP;
    uint8_t frame[13] = {0x80, out->route.target, 0xf0, stop ? 1 : 8, 0x20};
    if (!stop)
        micu_lighting_record(&out->route, frame + 4);
    size_t n = 4 + frame[3];
    frame[n] = kline_checksum(frame, n);
    micu_light_status_t *state = stop ? &out->release_state : &out->start_state;
    for (unsigned i = 0;; ++i) {
        *reply = (reply_t){0};
        *state = MICU_LIGHT_UNCERTAIN;
        micu_tx_t tx = io->send(io->ctx, false, frame, n + 1);
        if (stop)
            out->release_tx = tx;
        if (tx == MICU_NOT_SENT || tx == MICU_PROVIDER_FAILED) {
            *state = MICU_LIGHT_FAILED;
            if (stop && tx == MICU_NOT_SENT)
                out->start_state = MICU_LIGHT_UNCERTAIN;
        }
        if (tx != MICU_SENT)
            return MICU_IO_ERROR;
        micu_status_t status = receipt(lamp, stop, reply);
        if (reply->retry && i < 2 && op != CLEANUP_ONLY)
            continue;
        if (status == MICU_OK)
            *state = MICU_LIGHT_ACK;
        else if (status == MICU_REJECTED)
            *state = MICU_LIGHT_REJECTED;
        return status;
    }
}

static micu_status_t test_light(micu_session_t *s, micu_lighting_wait_t wait,
                                micu_lighting_result_t *out, bool *reopen) {
    const lighting_t lamp = {s, out, wait};
    bool classic = s->result.family == MICU_CLASSIC;
    out->outcome = "unresolved";
    reply_t reply;
    micu_status_t status = action(&lamp, START_LAMP, &reply);
    out->nrc = reply.nrc;
    if (status == MICU_REJECTED) {
        /* VKWP exhaustion and callbacks 66/68/69 map to status 11.
         * Only a download can restart the outer BCANFT loop. */
        *reopen = classic && (reply.retry || out->nrc == 0x22 ||
                              out->nrc == 0x36 || out->nrc == 0x37);
        if (classic)
            out->outcome = out->nrc == 0x10 ? "status_100" : "unsupported";
        else
            out->outcome =
                out->nrc == 0x11 || out->nrc == 0x31 ? "unsupported" : "failed";
        return status;
    }
    if (status != MICU_OK && !reply.cleanup) {
        if (status != MICU_CANCELLED &&
            out->start_state == MICU_LIGHT_UNCERTAIN)
            out->release_state = MICU_LIGHT_FAILED;
        return status;
    }
    /* Cleanup after a quiet window or a bounded burst is never a second
     * activation, a positive start, or permission to retry a release. */
    bool cleanup = reply.cleanup;
    if (!cleanup)
        out->outcome = classic ? "testing_dialog" : "testing";
    micu_status_t end =
        action(&lamp, cleanup ? CLEANUP_ONLY : RELEASE_LAMP, &reply);
    out->release_nrc = reply.nrc;
    if (cleanup) {
        out->release = "unconfirmed";
        return status;
    }
    out->release = "stop_result_unconfirmed";
    if (end == MICU_OK)
        out->release = classic ? "released" : "stop_positive";
    else if (end == MICU_REJECTED)
        out->release = classic ? "release_failed" : "stop_negative";
    return end;
}

micu_status_t micu_lighting_run(const micu_lighting_request_t *q,
                                const micu_io_t *io, micu_lighting_wait_t wait,
                                micu_lighting_result_t *out) {
    if (!out)
        return MICU_INVALID;
    *out = (micu_lighting_result_t){.outcome = "not_started",
                                    .release = "not_reached",
                                    .release_tx = MICU_NOT_SENT};
    if (!q || !wait || (unsigned)q->light >= MICU_LIGHTING_COUNT)
        return MICU_INVALID;
    bool classic = q->family == MICU_CLASSIC;
    if (classic && q->light == MICU_DRL && !q->validated) {
        out->outcome = "validation_required";
        return MICU_REJECTED;
    }
    if (q->family == MICU_COUNTED && (!q->level || q->level > 3)) {
        out->outcome = "needs_user_level";
        return MICU_REJECTED;
    }
    if (q->family == MICU_COUNTED && q->light == MICU_DRL && q->level < 2) {
        out->outcome = "insufficient_level";
        return MICU_REJECTED;
    }
    micu_session_t s = {.io = io,
                        .result.family = q->family,
                        .link_count = q->links,
                        .wire_reads = !classic,
                        .classic = classic ? &q->classic : NULL};
    micu_status_t status = micu_scan(&s);
    if (status != MICU_OK) {
        out->outcome = micu_status_name(status);
        return status;
    }
    out->gateway = s.result.gateway;
    out->slow = s.result.slow;
    if (!micu_lighting_select(&s.result, q->light, &out->route)) {
        out->outcome = "binding_unresolved";
        return MICU_BAD_IDENTITY;
    }
    /* Classic 5597 can call a role with no corresponding child lookup.
     * Report a candidate when available, never retarget on a miss. */
    if (classic) {
        for (size_t i = 0; i < s.result.identity_count; ++i) {
            const micu_identity_t *id = &s.result.identities[i];
            if (id->address == out->route.target) {
                micu_lookup(MICU_CLASSIC, id, &out->binding);
                break;
            }
        }
    }
    for (unsigned i = 0; i < 3; ++i) {
        bool reopen = false;
        out->nrc = 0;
        out->outcome = "not_started";
        status = micu_open_channel(&s);
        if (classic && status == MICU_NO_GATEWAY) {
            out->outcome = "opens_exhausted";
            continue;
        }
        if (status == MICU_OK)
            status = enter(&s, out);
        if (status == MICU_OK)
            status = test_light(&s, wait, out, &reopen);
        micu_status_t close = micu_close_channel(&s);
        if (close != MICU_OK)
            return close;
        if (!reopen)
            break;
    }
    return status;
}
