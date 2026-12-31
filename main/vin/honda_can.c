/* SPDX-License-Identifier: GPL-3.0-only */
#include "honda_can.h"

#include <string.h>
#include "esp_timer.h"
#include "honda_can_vin.h"
#include "isotp.h"
#include "vif.h"

#define RX_BASE (CAN_EFF_FLAG | 0x18daf100u)
#define TX_BASE (CAN_EFF_FLAG | 0x18da00f1u)

/* Fresh direct test.dll profile: RAW304 reads 350 ms; methods 300/310
 * start at 100 ms. First frame and RC78 change the message wait, separately
 * from the ISO-TP inter-frame timer. Each empty operation allows three sends.
 */
enum { INITIAL_US = 100000, MESSAGE_US = 1750000, PENDING_US = 5000000 };

typedef struct {
    vin_can_bus_t bus;
    uint32_t request_us;
} session_t;

enum receive_mode { INVENTORY, RESPONSE };

/* RAW304's pass filter precedes timestamp and payload checks. Its window
 * and empty-operation semantics belong to HDS, not the shared CAN helper. */
static vin_status_t receive(session_t *s, struct can_frame *frame,
                            int64_t until, enum receive_mode mode) {
    for (unsigned drained = 0; drained < 4096;) {
        if (!vin_can_active(&s->bus))
            return vin_can_failure(&s->bus, VIN_IO_ERROR);
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool drain = now >= until;
        bus_msg_t msg;
        bus_msg_init(&msg, frame->data, sizeof(frame->data));
        int n = 0;
        vin_status_t status = vin_can_receive(&s->bus, &msg, drain ? 0 : 1, &n);
        if (status == VIN_ABSENT) {
            if (drain)
                return VIN_NO_ENGINE;
            continue;
        }
        if (status != VIN_OK)
            return status;
        ++drained;
        if (mode == INVENTORY && (msg.id & ~0xffu) != RX_BASE)
            continue;
        status = vin_can_stamp(&s->bus, msg.timestamp_us);
        if (status != VIN_OK)
            return status;
        if (n != msg.len || n > 8 || (msg.id & CAN_RTR_FLAG))
            return VIN_INVALID;
        if (!vin_can_diagnostic(msg.id))
            continue;
        if ((int32_t)(s->bus.rx_us - s->request_us) <= 0 ||
            vin_can_at(s->bus.rx_us) >= until)
            return VIN_CONFLICT;
        if ((msg.id & ~0xffu) != RX_BASE)
            return VIN_CONFLICT;
        if (n != 8)
            return VIN_INVALID;
        frame->id = msg.id;
        frame->dlc = (uint8_t)n;
        return VIN_OK;
    }
    return VIN_IO_ERROR;
}

static vin_status_t send_frame(session_t *s, const struct can_frame *frame,
                               bool request) {
    vin_status_t status = vin_can_send(&s->bus, frame, request);
    if (status == VIN_OK && request)
        s->request_us = s->bus.tx_us;
    return status;
}

static vin_status_t inventory(void *ctx, uint8_t *addresses, size_t capacity,
                              size_t *count) {
    session_t *s = ctx;
    struct can_frame frame;
    vin_status_t status = vin_can_monitor(&s->bus, esp_timer_get_time());
    if (status != VIN_ABSENT && status != VIN_OK)
        return status;
    const struct can_frame request = {
        .id = CAN_EFF_FLAG | 0x18dbeff1u, .dlc = 3, .data = {2, 0x3e, 0}};
    int64_t end = esp_timer_get_time() + 52LL * 350000;
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        status = send_frame(s, &request, true);
        if (status != VIN_OK)
            return status;
        unsigned accepted = 0;
        for (;;) {
            int64_t until = esp_timer_get_time() + 350000;
            if (until > end)
                return VIN_IO_ERROR;
            status = receive(s, &frame, until, INVENTORY);
            if (status == VIN_NO_ENGINE)
                break;
            if (status != VIN_OK)
                return status;
            /* A951: every matching completion restarts the read, but only
             * 7E contributes an address. Keep duplicate occurrences. */
            if (frame.data[1] != 0x7e)
                continue;
            if (++accepted > 255)
                return VIN_INVALID;
            if (accepted <= capacity)
                addresses[accepted - 1] = (uint8_t)frame.id;
        }
        if (accepted) {
            *count = accepted < capacity ? accepted : capacity;
            return VIN_OK;
        }
    }
    return VIN_NO_ENGINE;
}

static int64_t message_deadline(const isotp_rx_t *rx, int64_t until) {
    if (rx->state == ISOTP_RX_CF) {
        int64_t now = esp_timer_get_time();
        int64_t gap = now + (int32_t)(rx->deadline_us - (uint32_t)now);
        if (gap < until)
            return gap;
    }
    return until;
}

static vin_status_t flow_control(session_t *s, isotp_rx_t *rx) {
    struct can_frame frame;
    if (isotp_rx_flow_control(rx, &frame, (uint32_t)esp_timer_get_time()) !=
        ISOTP_FRAME)
        return VIN_INVALID;
    vin_status_t status = send_frame(s, &frame, false);
    if (status != VIN_OK)
        return status;
    return isotp_rx_confirm(rx, true, s->bus.tx_us) ? VIN_INVALID : VIN_OK;
}

static vin_status_t read_attempt(session_t *s, uint8_t address, uint16_t did,
                                 uint8_t *data, size_t capacity,
                                 size_t *length) {
    const uint32_t tx = TX_BASE | ((uint32_t)address << 8),
                   source = RX_BASE | address;
    struct can_frame frame = {
        .id = tx, .dlc = 8, .data = {3, 0x22, did >> 8, did & 255}};
    vin_status_t status = send_frame(s, &frame, true);
    if (status != VIN_OK)
        return status;
    isotp_config_t cfg = isotp_config_default(tx, source);
    isotp_rx_t rx;
    isotp_rx_init(&rx, &cfg, NULL, ISOTP_MAX_PAYLOAD);
    uint8_t prefix[3 + VIN_FIELD_MAX] = {0};
    int64_t until = vin_can_at(s->bus.tx_us) + INITIAL_US;
    bool pending = false;
    for (;;) {
        status = receive(s, &frame, message_deadline(&rx, until), RESPONSE);
        if (status != VIN_OK)
            return status == VIN_NO_ENGINE && rx.offset ? VIN_INVALID : status;
        if (frame.id != source)
            return VIN_CONFLICT;
        /* FC belongs to this request, but its consecutive frames must be
         * newer than FC itself. Other functional responders need only be
         * newer than the original request, not this transport control. */
        if (rx.state == ISOTP_RX_CF &&
            (int32_t)(s->bus.rx_us - s->bus.tx_us) <= 0)
            return VIN_CONFLICT;
        bool single = frame.data[0] >= 1 && frame.data[0] <= 7;
        if (!rx.offset && single &&
            ((frame.data[0] == 3 && frame.data[1] == 0x7f &&
              frame.data[2] != 0x22) ||
             (frame.data[1] >= 0x40 && frame.data[1] < 0x7f &&
              frame.data[1] != 0x62))) {
            until = vin_can_at(s->bus.rx_us) + INITIAL_US;
            pending = false;
            continue;
        }
        if (!memcmp(frame.data, "\x03\x7f\x22", 3)) {
            if (rx.offset)
                return VIN_INVALID;
            if (frame.data[3] == 0x78) {
                until = vin_can_at(s->bus.rx_us) + PENDING_US;
                pending = true;
                continue;
            }
            if (frame.data[3])
                return VIN_UNAVAILABLE;
            /* Reserved zero preserves an initialized scalar/ID result,
             * never an unobserved VIN count or field. */
            if (did == 0xf190)
                return VIN_INVALID;
            memset(data, 0, capacity);
            *length = capacity;
            return VIN_OK;
        }
        isotp_segment_t segment;
        int rc = isotp_rx_feed(&rx, &frame, s->bus.rx_us, &segment);
        if (rc <= ISOTP_IGNORED || segment.replaced || segment.padding_error)
            return VIN_INVALID;
        if (segment.offset < sizeof(prefix)) {
            size_t n = sizeof(prefix) - segment.offset;
            if (n > segment.length)
                n = segment.length;
            memcpy(prefix + segment.offset, segment.data, n);
        }
        if (rx.total < 3 || prefix[0] != 0x62 || prefix[1] != (did >> 8) ||
            prefix[2] != (did & 255))
            return VIN_INVALID;
        if (did == 0xf190 && rx.total > 3 && prefix[3] && prefix[3] != 0xff &&
            (prefix[3] > VIN_FIELD_MAX - 1 || rx.total < 4u + prefix[3]))
            return VIN_INVALID;
        if (rc == ISOTP_COMPLETE) {
            *length = rx.total - 3;
            if (*length > capacity)
                *length = capacity;
            memcpy(data, prefix + 3, *length);
            return *length ? VIN_OK : VIN_UNAVAILABLE;
        }
        if (segment.started) {
            until =
                vin_can_at(s->bus.rx_us) + (pending ? PENDING_US : MESSAGE_US);
            status = flow_control(s, &rx);
            if (status != VIN_OK)
                return status;
        }
    }
}

static vin_status_t read_did(void *ctx, uint8_t address, uint16_t did,
                             uint8_t *data, size_t capacity, size_t *length) {
    session_t *s = ctx;
    /* This adapter projects classic fields, not arbitrary ECU records.
     * Keep future callers within the prefix retained by read_attempt. */
    if (!data || !length || !capacity || capacity > VIN_FIELD_MAX)
        return VIN_INVALID;
    memset(data, 0, capacity);
    *length = 0;
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        vin_status_t status =
            read_attempt(s, address, did, data, capacity, length);
        if (status != VIN_NO_ENGINE)
            return status;
    }
    return VIN_UNAVAILABLE;
}

/* Method 310 keeps collecting after a selected positive. A terminal NRC
 * from any filtered source ends classification; RC78 extends the read even
 * after a scalar. Classification never replaces the selected VIN source. */
static vin_status_t classify(void *ctx, uint8_t address) {
    session_t *s = ctx;
    uint32_t source = RX_BASE | address;
    const struct can_frame request = {
        .id = CAN_EFF_FLAG | 0x18db33f1u, .dlc = 8, .data = {2, 1, 0x13}};
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        vin_status_t status = send_frame(s, &request, true);
        if (status != VIN_OK)
            return status;
        isotp_config_t cfg =
            isotp_config_default(TX_BASE | ((uint32_t)address << 8), source);
        isotp_rx_t rx;
        isotp_rx_init(&rx, &cfg, NULL, ISOTP_MAX_PAYLOAD);
        int64_t until = vin_can_at(s->bus.tx_us) + INITIAL_US;
        bool done = false, aggregate = false, pending = false;
        uint8_t service = 0;
        for (;;) {
            struct can_frame frame;
            status = receive(s, &frame, message_deadline(&rx, until), RESPONSE);
            if (status == VIN_NO_ENGINE) {
                if (done)
                    return VIN_OK;
                if (rx.offset)
                    return VIN_INVALID;
                if (aggregate)
                    return VIN_OK;
                break;
            }
            if (status != VIN_OK)
                return status;
            bool single = frame.data[0] >= 1 && frame.data[0] <= 7;
            bool positive =
                single && frame.data[0] >= 2 && frame.data[1] == 0x41;
            if (!memcmp(frame.data, "\x03\x7f\x01", 3)) {
                if (rx.offset && !done)
                    return VIN_CONFLICT;
                if (frame.data[3] != 0x78)
                    return VIN_OK;
                until = vin_can_at(s->bus.rx_us) + PENDING_US;
                pending = true;
                continue;
            }
            if (single && (done || (frame.id != source && !rx.offset))) {
                until = vin_can_at(s->bus.rx_us) + INITIAL_US;
                pending = false;
            }
            if (frame.id != source) {
                aggregate |= positive;
                continue;
            }
            if (rx.state == ISOTP_RX_CF &&
                (int32_t)(s->bus.rx_us - s->bus.tx_us) <= 0)
                return VIN_CONFLICT;
            if (done) {
                if (single && (positive || frame.data[1] != 0x41))
                    continue;
                return VIN_CONFLICT;
            }
            isotp_segment_t segment;
            int rc = isotp_rx_feed(&rx, &frame, s->bus.rx_us, &segment);
            if (rc <= ISOTP_IGNORED || segment.replaced ||
                segment.padding_error)
                return VIN_INVALID;
            if (segment.started)
                service = segment.data[0];
            if (rc == ISOTP_COMPLETE) {
                until = vin_can_at(s->bus.rx_us) + INITIAL_US;
                pending = false;
                if (service != 0x41) {
                    isotp_rx_init(&rx, &cfg, NULL, ISOTP_MAX_PAYLOAD);
                    continue;
                }
                if (rx.total < 2)
                    return VIN_INVALID;
                done = true;
            } else if (segment.started) {
                until = vin_can_at(s->bus.rx_us) +
                        (pending ? PENDING_US : MESSAGE_US);
                status = flow_control(s, &rx);
                if (status != VIN_OK)
                    return status;
            }
        }
    }
    return VIN_OK;
}

vin_status_t honda_can_read_observed(const vin_can_observation_t *seen,
                                     vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!seen || seen->bitrate != 500000 || !out)
        return VIN_INVALID;
    session_t session = {0};
    vin_status_t status =
        vin_can_init(&session.bus, &seen->owner, seen->deadline);
    if (status != VIN_OK)
        return status;
    status = vin_can_open(&session.bus, seen->bitrate, false);
    if (status != VIN_OK)
        return status;
    const honda_can_vin_io_t io = {.ctx = &session,
                                   .inventory = inventory,
                                   .read = read_did,
                                   .classify = classify};
    vin_result_t candidate = {0};
    status = honda_can_vin_read(&io, &candidate);
    status = vin_can_close(&session.bus, status);
    if (status == VIN_OK)
        *out = candidate;
    return status;
}

vin_status_t honda_can_read(const vin_owner_t *owner, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out)
        return VIN_INVALID;
    vin_can_observation_t seen;
    vin_status_t status = vin_can_observe(owner, false, &seen);
    if (status != VIN_OK)
        return status == VIN_ABSENT ? VIN_NO_ENGINE : status;
    return honda_can_read_observed(&seen, out);
}
