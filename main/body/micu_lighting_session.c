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
    status = micu_counted_entry(s);
    if (status != MICU_OK)
        return status;
    return gateway == out->route.target ? MICU_OK
                                        : factory(s, out->route.target, out);
}

typedef struct {
    bool retry, quiet;
    uint8_t nrc;
} reply_t;

static micu_status_t receipt(const micu_session_t *s,
                             const micu_lighting_route_t *route, bool stop,
                             reply_t *reply) {
    bool counted = s->result.family == MICU_COUNTED;
    /* Manual direct VKWP applies the extended window to the exterior
     * commands except DRL, which retains the ordinary 650 ms window. */
    uint32_t deadline = (counted                    ? 1500u
                         : route->light == MICU_DRL ? 650u
                                                    : 1100u) *
                        1000u;
    uint32_t previous = 0;
    uint8_t sid = stop ? 0x20 : 0x30;
    for (;;) {
        micu_frame_t frame = {0};
        micu_rx_t rx = s->io->receive(s->io->ctx, deadline, &frame);
        if (!stop && rx == MICU_RX_ACTION_TIMEOUT && !frame.len &&
            frame.elapsed_us >= deadline)
            reply->quiet = true;
        if (rx != MICU_RX_FRAME || frame.elapsed_us >= deadline ||
            frame.elapsed_us < previous ||
            (!counted && deadline == 2000000 && frame.elapsed_us == previous))
            return MICU_IO_ERROR;
        size_t len;
        const uint8_t *p = micu_payload(&frame, route->target, &len);
        if (!p)
            return MICU_BAD_FRAME;
        if (p[0] != KLINE_SVC_NEG_RESP) {
            if (p[0] != sid + 0x40 || (counted && len != (stop ? 1 : 2)))
                return MICU_BAD_FRAME;
            if (!stop && (len < 2 || p[1] != route->local_id))
                return counted ? MICU_BAD_FRAME : MICU_REJECTED;
            return MICU_OK;
        }
        if (len != 3 ||
            (p[1] != sid && !(counted && p[2] == KLINE_NRC_RESPONSE_PENDING)))
            return MICU_BAD_FRAME;
        if (p[2] != KLINE_NRC_RESPONSE_PENDING) {
            reply->nrc = p[2];
            reply->retry = !counted && !micu_classic_terminal(p[2]);
            return MICU_REJECTED;
        }
        /* Pending keeps the same write outstanding. The counted slot
         * renews P2* while classic retains one absolute TX-relative limit. */
        previous = frame.elapsed_us;
        if (previous > UINT32_MAX - MICU_P2_STAR_US)
            return MICU_IO_ERROR;
        deadline = counted ? previous + MICU_P2_STAR_US : 2000000;
    }
}

typedef enum { START_LAMP, RELEASE_LAMP, CLEANUP_ONLY } operation_t;

static micu_status_t action(const micu_session_t *s,
                            micu_lighting_result_t *out, operation_t op,
                            reply_t *reply) {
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
        micu_tx_t tx = s->io->send(s->io->ctx, false, frame, n + 1);
        if (stop)
            out->release_tx = tx;
        if (tx == MICU_NOT_SENT || tx == MICU_PROVIDER_FAILED)
            *state = MICU_LIGHT_FAILED;
        if (tx != MICU_SENT)
            return MICU_IO_ERROR;
        micu_status_t status = receipt(s, &out->route, stop, reply);
        if (reply->retry && i < 2 && op != CLEANUP_ONLY)
            continue;
        if (status == MICU_OK)
            *state = MICU_LIGHT_ACK;
        else if (status == MICU_REJECTED)
            *state = MICU_LIGHT_REJECTED;
        return status;
    }
}

static micu_status_t test_light(micu_session_t *s,
                                micu_lighting_dialog_t dialog,
                                micu_lighting_result_t *out, bool *reopen) {
    bool classic = s->result.family == MICU_CLASSIC;
    out->outcome = "unresolved";
    reply_t reply;
    micu_status_t status = action(s, out, START_LAMP, &reply);
    out->nrc = reply.nrc;
    /* A confirmed quiet window cannot establish a dialog or a provider
     * retry. The manual adapter permits one same-target cleanup only. */
    if (reply.quiet) {
        action(s, out, CLEANUP_ONLY, &reply);
        out->release = "unconfirmed";
        out->release_nrc = reply.nrc;
        return status;
    }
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
    }
    if (status != MICU_OK)
        return status;
    out->outcome = classic ? "testing_dialog" : "testing";
    /* A classic child alone does not establish KEEP_AWAKE_TARGET.
     * Slow counted detection has no confirmed enable step. */
    uint32_t idle_ms = classic
                           ? (out->route.target == s->result.gateway ? 2500 : 0)
                           : (s->result.slow ? 0 : 2000);
    status = dialog(s->io->ctx, &out->route, idle_ms);
    if (status != MICU_OK) {
        if (classic)
            out->release = "release_skipped";
        return status;
    }
    out->release = "stop_result_unconfirmed";
    status = action(s, out, RELEASE_LAMP, &reply);
    out->release_nrc = reply.nrc;
    if (status == MICU_OK)
        out->release = classic ? "released" : "stop_positive";
    else if (status == MICU_REJECTED)
        out->release = classic ? "release_failed" : "stop_negative";
    return status;
}

micu_status_t micu_lighting_run(const micu_lighting_request_t *q,
                                const micu_io_t *io,
                                micu_lighting_dialog_t dialog,
                                micu_lighting_result_t *out) {
    if (!out)
        return MICU_INVALID;
    *out = (micu_lighting_result_t){.outcome = "not_started",
                                    .release = "not_reached",
                                    .release_tx = MICU_NOT_SENT};
    if (!q || !dialog || (unsigned)q->light >= MICU_LIGHTING_COUNT)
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
                        .classic = classic ? &q->classic : NULL};
    micu_status_t status = micu_scan(&s);
    if (status != MICU_OK) {
        out->outcome = micu_status_name(status);
        return status;
    }
    out->gateway = s.result.gateway;
    out->slow = s.result.slow;
    const micu_identity_t *id =
        micu_lighting_select(&s.result, q->light, &out->route);
    if (!id || (classic && micu_lookup(q->family, id, &out->binding) !=
                               MICU_CLASSIC_CANDIDATE)) {
        out->outcome = "binding_unresolved";
        return MICU_BAD_IDENTITY;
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
            status = test_light(&s, dialog, out, &reopen);
        micu_status_t close = micu_close_channel(&s);
        if (close != MICU_OK)
            return close;
        if (!reopen)
            break;
    }
    return status;
}
