/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_internal.h"

#include <string.h>
#include "kline_codec.h"

typedef struct {
    uint8_t *data;
    uint8_t *len;
} micu_read_t;

/* Classic mode 2, test.dll F441. This mapping applies only to a returned
 * API code. In particular its native default must never mask a UART fault. */
static uint8_t api_status(int32_t code, bool flag) {
    static const uint8_t raw[] = {
        0x20, 0x21, 0x22, 0x23, 0x24, 0x27, 0x26, 0x27, 0x28,
        0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x2e, 0x2f, 0x30, 0x31,
        0x32, 0x33, 0x34, 0x35, 0x36, 0x27, 0x27, 0x27, 0x27,
    };
    if (flag && code == 0x16)
        return 0x27;
    if (flag && code == 0x0e)
        return 0x34;
    if ((uint32_t)code < sizeof raw)
        return raw[code];
    if (code == 0x30 || code == 0x1002)
        return 0x34;
    if (code == 0x100 || code == 0x101)
        return 0x28;
    if ((code >= 0x102 && code <= 0x106) || code == 0x1001)
        return 0x27;
    return 0x20;
}

bool micu_classic_wake_status(bool slow, const micu_ioctl_result_t *reply,
                              micu_wake_status_t *out) {
    if (!out || !reply || (reply->len && !reply->data) ||
        (slow && reply->len > 2) || (!slow && !reply->api && !reply->data))
        return false;
    /* 11B99 checks the complete fast IOCTL buffer. 11DB8 discards the
     * returned slow keys and maps the completed API status directly. */
    int32_t code = reply->api;
    if (!slow && (code || !reply->len ||
                  kline_checksum(reply->data, reply->len - 1) !=
                      reply->data[reply->len - 1]))
        code = 7;
    uint8_t raw = api_status(code, reply->mode_flag);
    *out = (micu_wake_status_t){
        .raw = raw, .status = 11, .default_success = code && raw == 0x20};
    switch (raw) {
    case 0x20:
        out->status = 0;
        break;
    case 0x21:
        out->status = 1;
        break;
    case 0x23:
    case 0x34:
        out->status = 3;
        break;
    case 0x22:
    case 0x28:
    case 0x35:
        out->status = 12;
        break;
    }
    return true;
}

/* Both physical header forms occur on the return path. Never use a byte
 * from another route, a truncated packet or an unchecked negative to
 * decide which controller to address next. */
const uint8_t *micu_payload(const micu_frame_t *frame, uint8_t address,
                            size_t *size) {
    const uint8_t *p = frame->bytes;
    size_t n = frame->len;
    if (n < 5 || n > sizeof frame->bytes ||
        kline_addr_mode(p[0]) != KLINE_ADDR_PHYSICAL || p[1] != 0xf0 ||
        p[2] != address)
        return NULL;
    size_t header = (p[0] & 0x3f) ? 3 : 4;
    *size = header == 3 ? p[0] & 0x3f : p[3];
    if (!*size || header + *size + 1 != n || !kline_frame_ok(p, n))
        return NULL;
    return p + header;
}

static micu_status_t positive_read(const uint8_t *p, size_t len, bool counted,
                                   uint8_t local, micu_read_t *out) {
    if (p[0] != 0x61 || (counted && len != 2 + MICU_PAGE_WIDTH))
        return MICU_BAD_FRAME;
    /* VKWP maps a missing/wrong echo and a zero-byte delivery to a
     * completed miss. Local 00 needs only a nonempty response. */
    if (len < 2 || p[1] != local)
        return counted ? MICU_BAD_FRAME : MICU_REJECTED;
    if (len == 2)
        return MICU_REJECTED;
    if (!local)
        return MICU_OK;
    if (len - 2 > MICU_PAGE_WIDTH)
        return local == MICU_ID_LOCAL ? MICU_BAD_IDENTITY : MICU_BAD_ROSTER;
    if (out->data)
        memcpy(out->data, p + 2, len - 2);
    if (out->len)
        *out->len = len - 2;
    return MICU_OK;
}

/* The classic provider maps these NRCs immediately. Other completed
 * negatives share the two retry credits with settled empty reads. */
bool micu_classic_terminal(uint8_t nrc) {
    static const uint8_t mapped[] = {0x10, 0x11, 0x12, 0x22, 0x23,
                                     0x31, 0x33, 0x35, 0x36, 0x37};
    return memchr(mapped, nrc, sizeof mapped) != NULL;
}

typedef enum { PLAIN, FAST, COUNTED_ENTRY } init_t;

static micu_status_t exchange(micu_session_t *s, const uint8_t *tx, size_t n,
                              init_t init, uint32_t window_ms,
                              micu_read_t *out) {
    bool fast = init != PLAIN;
    const micu_io_t *io = s->io;
    bool counted = s->result.family == MICU_COUNTED;
    bool wake = !out;
    /* Classic retries its whole wake. The counted slow writer can repeat
     * only the separate STARTCOMM write after a single five-baud init. */
    unsigned attempts = !wake      ? 1
                        : !counted ? MICU_CLASSIC_WAKE_ATTEMPTS
                        : fast     ? 1
                                   : 3;
    unsigned credits = 2;
    for (;;) {
        micu_tx_t sent = io->send(io->ctx, fast, tx, n);
        if (sent == MICU_PROVIDER_FAILED && wake) {
            if (--attempts)
                continue;
            /* Writer exhaustion alone cannot certify the counted outer
             * service exception needed for five-baud recovery. */
            return counted ? MICU_IO_ERROR : MICU_REJECTED;
        }
        if (sent != MICU_SENT)
            return MICU_IO_ERROR;
        uint32_t previous = 0, deadline = window_ms * 1000u;
        for (;;) {
            micu_frame_t frame = {0};
            micu_rx_t rx = io->receive(io->ctx, deadline, &frame);
            if (counted && rx == MICU_RX_SERVICE_FAILED && !frame.len) {
                s->service_failed = true;
                return MICU_REJECTED;
            }
            if (!counted && !wake && rx == MICU_RX_SETTLED_EMPTY &&
                !frame.len && frame.elapsed_us >= deadline) {
                if (!credits)
                    return MICU_REJECTED;
                --credits;
                break;
            }
            /* The counted read scheduler consumes the current poll before
             * debiting it. Only an earlier expired pass closes that slot. */
            uint32_t checked =
                counted && !wake ? frame.previous_poll_us : frame.elapsed_us;
            if (rx != MICU_RX_FRAME || checked >= deadline ||
                frame.elapsed_us < previous)
                return MICU_IO_ERROR;
            size_t len;
            const uint8_t *p = micu_payload(&frame, tx[1], &len);
            if (!p)
                return MICU_BAD_FRAME;
            if (len == 3 && p[0] == KLINE_SVC_NEG_RESP) {
                /* The counted slot consumes pending before matching the SID.
                 * Its time base stays at the original confirmed TX end. */
                if (counted && p[2] == KLINE_NRC_RESPONSE_PENDING) {
                    /* Ordinary reads reload P2* before charging the
                     * current pass in 100 us ticks. The separate wake
                     * window runs from receipt, not a read dispatch. */
                    uint32_t base = wake ? frame.elapsed_us
                                         : frame.previous_poll_us /
                                               MICU_COUNTED_TICK_US *
                                               MICU_COUNTED_TICK_US;
                    if (base >= deadline || base > UINT32_MAX - MICU_P2_STAR_US)
                        return MICU_IO_ERROR;
                    previous = frame.elapsed_us;
                    deadline = base + MICU_P2_STAR_US;
                    if (previous >= deadline)
                        return MICU_IO_ERROR;
                    continue;
                }
                /* Only the FT_303_02 entry GNR treats the service byte
                 * as a value. A completed negative returns to the caller
                 * normally. Detection still requires a correlated SID. */
                if (init == COUNTED_ENTRY)
                    return MICU_OK;
                if (p[1] != (wake ? KLINE_SVC_START_COMM : 0x21))
                    return MICU_BAD_FRAME;
                if (wake)
                    return counted ? MICU_REJECTED : MICU_BAD_FRAME;
                if (!counted) {
                    if (p[2] == KLINE_NRC_RESPONSE_PENDING)
                        break; /* Repeat the same write without a debit. */
                    if (!micu_classic_terminal(p[2]) && credits) {
                        --credits;
                        break;
                    }
                }
                return MICU_REJECTED;
            }
            if (wake)
                return p[0] == KLINE_SVC_START_COMM_RESP &&
                               (!counted || len == 3)
                           ? MICU_OK
                           : MICU_BAD_FRAME;
            return positive_read(p, len, counted, tx[5], out);
        }
    }
}

static micu_status_t wake_channel(micu_session_t *s, init_t init) {
    bool fast = init != PLAIN;
    static const uint8_t request[] = {0x81, 0x46, 0xf0, 0x81, 0x38};
    const micu_io_t *io = s->io;
    bool classic = s->result.family == MICU_CLASSIC;
    if (classic && io->classic_ioctl) {
        for (unsigned i = 0; i < MICU_CLASSIC_WAKE_ATTEMPTS; ++i) {
            micu_ioctl_result_t reply = {0};
            micu_wake_status_t status;
            if (!io->classic_ioctl(io->ctx, fast ? 5 : 4,
                                   fast ? request : request + 1,
                                   fast ? sizeof request : 1, &reply) ||
                !micu_classic_wake_status(!fast, &reply, &status))
                return MICU_IO_ERROR;
            if (!status.status)
                return MICU_OK;
        }
        return MICU_REJECTED;
    }
    if (!fast) {
        uint8_t keys[2];
        unsigned attempts = classic ? MICU_CLASSIC_WAKE_ATTEMPTS : 1;
        for (;;) {
            micu_tx_t result = io->five_baud(io->ctx, 0x46, keys);
            if (result == MICU_SENT)
                break;
            if (result != MICU_PROVIDER_FAILED)
                return MICU_IO_ERROR;
            if (!--attempts)
                return MICU_NO_GATEWAY;
        }
        /* The classic retained refresh ends here. Only P2FULL follows
         * the five-baud handshake with a separate StartCommunication. */
        if (classic)
            return MICU_OK;
    }
    return exchange(s, request, sizeof request, init,
                    fast ? MICU_FAST_MS : MICU_SLOW_START_MS, NULL);
}

micu_status_t micu_counted_entry(micu_session_t *s) {
    return wake_channel(s, COUNTED_ENTRY);
}

micu_status_t micu_wake(micu_session_t *s, bool fast) {
    s->service_failed = false;
    micu_status_t status = wake_channel(s, fast ? FAST : PLAIN);
    if (!fast && status == MICU_OK) {
        s->result.gateway = 0x10;
        s->result.slow = true;
    }
    if (!fast && s->result.family == MICU_CLASSIC && status == MICU_REJECTED)
        return MICU_NO_GATEWAY;
    return status;
}

micu_status_t micu_read(micu_session_t *s, uint8_t address, uint8_t local,
                        uint8_t data[MICU_PAGE_WIDTH], uint8_t *len) {
    micu_read_t out = {.data = data, .len = len};
    s->service_failed = false;
    uint8_t request[] = {0x80, address, 0xf0, 3, 0x21, local, 1, 0};
    request[7] = kline_checksum(request, 7);
    uint32_t window = s->result.family == MICU_CLASSIC ? MICU_CLASSIC_READ_MS
                      : local == MICU_ID_LOCAL         ? MICU_COUNTED_ID_MS
                                                       : MICU_COUNTED_LOCAL_MS;
    return exchange(s, request, sizeof request, PLAIN, window, &out);
}
