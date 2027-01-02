/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_internal.h"

micu_status_t micu_open_channel(micu_session_t *s) {
    const micu_io_t *io = s->io;
    micu_open_t opened = io->open(io->ctx, s->result.family);
    if (s->result.family == MICU_CLASSIC) {
        if (opened == MICU_OPEN_RESET) {
            if (!io->reset || !io->reset(io->ctx))
                return MICU_OPEN_FAILED;
            opened = io->open(io->ctx, MICU_CLASSIC);
        }
        /* An empty handle skips this row. It cannot provide a retained
         * fast channel for a five-baud refresh at 10. */
        if (opened == MICU_OPEN_EMPTY || opened == MICU_OPEN_RESET)
            return MICU_NO_GATEWAY;
    }
    s->opened = opened == MICU_OPENED;
    return s->opened ? MICU_OK : MICU_OPEN_FAILED;
}

micu_status_t micu_close_channel(micu_session_t *s) {
    if (!s->opened)
        return MICU_OK;
    s->opened = false;
    return s->io->close(s->io->ctx);
}

/* Classic CM 4E16/4FEB. Each fast row owns a separate channel. The
 * final variant refreshes the retained 10 slot and skips local 00. */
static micu_status_t classic(micu_session_t *s) {
    static const uint8_t order[] = {0x13, 0x18, 0x17, 0x10};
    for (size_t i = 0; i < sizeof order; ++i) {
        micu_status_t status = micu_open_channel(s);
        if (status == MICU_NO_GATEWAY)
            continue;
        if (status != MICU_OK)
            return status;
        status = micu_wake(s, true);
        if (status == MICU_OK)
            status = micu_read(s, order[i], 0, NULL, NULL);
        if (status == MICU_OK) {
            s->result.gateway = order[i];
            return MICU_OK;
        }
        if (status != MICU_REJECTED)
            return status;
        if (order[i] == 0x10)
            return micu_wake(s, false);
        status = micu_close_channel(s);
        if (status != MICU_OK)
            return status;
    }
    return MICU_NO_GATEWAY;
}

/* P2FULL SystemDetectionKWP. Only a completed start or primary ID
 * rejection permits this transition. A variant miss never enters it. */
static micu_status_t recover_counted(micu_session_t *s) {
    micu_status_t status = micu_close_channel(s);
    if (status == MICU_OK)
        status = micu_open_channel(s);
    if (status == MICU_OK)
        status = micu_wake(s, false);
    if (status == MICU_OK)
        status = micu_identity(s, 0x10, NULL);
    return status;
}

static micu_status_t counted(micu_session_t *s) {
    micu_status_t status = micu_open_channel(s);
    if (status != MICU_OK)
        return status;
    status = micu_wake(s, true);
    if (status == MICU_REJECTED)
        return recover_counted(s);
    if (status != MICU_OK)
        return status;

    /* 18 is a second logical link on the same physical wake. */
    uint8_t gateway = 0x10;
    status = micu_read(s, gateway, 0, NULL, NULL);
    if (status == MICU_REJECTED) {
        gateway = 0x18;
        status = micu_read(s, gateway, 0, NULL, NULL);
    }
    if (status != MICU_OK)
        return status == MICU_REJECTED ? MICU_NO_GATEWAY : status;
    s->result.gateway = gateway;
    status = micu_identity(s, gateway, NULL);
    return status == MICU_REJECTED ? recover_counted(s) : status;
}

micu_status_t micu_scan(micu_session_t *s) {
    const micu_io_t *io = s->io;
    micu_family_t family = s->result.family;
    uint8_t link_count = s->link_count;
    if (!io || !io->open || !io->close || !io->send || !io->receive ||
        (!io->five_baud && !(family == MICU_CLASSIC && io->classic_ioctl)) ||
        (family != MICU_CLASSIC && family != MICU_COUNTED) ||
        (link_count &&
         (family != MICU_COUNTED || link_count < 43 || link_count > 45)))
        return MICU_INVALID;

    if (s->classic && !micu_prepare_classic(s))
        return MICU_INVALID;
    s->result.driver_removed = s->classic && s->classic->driver_removed;
    micu_status_t status = family == MICU_CLASSIC ? classic(s) : counted(s);
    if (status == MICU_OK)
        status = micu_roster(s);
    micu_status_t close = micu_close_channel(s);
    return close == MICU_OK ? status : close;
}

static micu_status_t discover(micu_family_t family, uint8_t link_count,
                              const micu_classic_profile_t *profile,
                              const micu_io_t *io, micu_result_t *out) {
    if (!out)
        return MICU_INVALID;
    *out = (micu_result_t){0};
    micu_session_t session = {.io = io,
                              .classic = profile,
                              .link_count = link_count,
                              .result.family = family};
    micu_status_t status = micu_scan(&session);
    if (status == MICU_OK)
        *out = session.result;
    return status;
}

micu_status_t micu_discover(micu_family_t family, uint8_t link_count,
                            const micu_io_t *io, micu_result_t *out) {
    return discover(family, link_count, NULL, io, out);
}

micu_status_t micu_discover_classic(const micu_classic_profile_t *profile,
                                    const micu_io_t *io, micu_result_t *out) {
    return discover(MICU_CLASSIC, 0, profile, io, out);
}

const char *micu_status_name(micu_status_t status) {
    static const char *const names[] = {"ok",
                                        "invalid profile",
                                        "channel unavailable",
                                        "I/O failed",
                                        "invalid reply",
                                        "request rejected",
                                        "no gateway",
                                        "invalid identity",
                                        "unresolved roster",
                                        "channel cleanup failed",
                                        "cancelled"};
    return (unsigned)status < sizeof names / sizeof names[0] ? names[status]
                                                             : "unknown";
}
