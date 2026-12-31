/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_can.h"

#include <limits.h>
#include <string.h>
#include "esp_timer.h"
#include "isotp.h"
#include "obd_can_vin.h"
#include "uds_can_vin.h"

enum { MAX_RESPONDERS = 8, REPLY_US = 500000, PENDING_US = 5000000 };

typedef struct {
    isotp_rx_t rx;
    uint32_t after;
    uint8_t data[UDS_CAN_VIN_MAX];
    bool complete, unsupported, pending;
} responder_t;

typedef struct {
    vin_can_bus_t bus;
    responder_t responders[MAX_RESPONDERS];
    size_t count;
    uint32_t sent_us;
    int64_t reply_until, pending_until;
    bool uds;
} scan_t;

static uint32_t physical(uint32_t response, bool extended) {
    if (!extended)
        return response >= 0x7e8 && response <= 0x7ef ? response - 8 : 0;
    if ((response & ~0xffu) != (CAN_EFF_FLAG | 0x18daf100u) ||
        (uint8_t)response == 0xf1 || (uint8_t)response == 0xff)
        return 0;
    return CAN_EFF_FLAG | 0x18da00f1u | ((response & 0xffu) << 8);
}

static int64_t gap_deadline(const responder_t *r) {
    int64_t now = esp_timer_get_time();
    return now + (int32_t)(r->rx.deadline_us - (uint32_t)now);
}

/* First responders have one fixed discovery window. An established ECU's
 * pending or segmented reply owns its own deadline; it cannot admit a late
 * new ECU or extend another ECU's ISO-TP gap. */
static int64_t next_deadline(const scan_t *s) {
    int64_t now = esp_timer_get_time();
    int64_t until = now < s->reply_until ? s->reply_until : INT64_MAX;
    for (size_t i = 0; i < s->count; ++i) {
        const responder_t *r = &s->responders[i];
        if (r->complete || r->unsupported)
            continue;
        if (r->pending && s->pending_until < until)
            until = s->pending_until;
        if (r->rx.state == ISOTP_RX_CF && gap_deadline(r) < until)
            until = gap_deadline(r);
    }
    return until == INT64_MAX ? now : until;
}

static vin_status_t receive(scan_t *s, struct can_frame *frame, int64_t until) {
    for (unsigned drained = 0; drained < 4096;) {
        if (!vin_can_active(&s->bus))
            return vin_can_failure(&s->bus, VIN_IO_ERROR);
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bus_msg_t msg;
        bus_msg_init(&msg, frame->data, sizeof(frame->data));
        int n = 0;
        bool drain = now >= until;
        vin_status_t status = vin_can_receive(&s->bus, &msg, drain ? 0 : 1, &n);
        if (status == VIN_ABSENT) {
            if (drain)
                return VIN_ABSENT;
            continue;
        }
        if (status != VIN_OK)
            return status;
        ++drained;
        status = vin_can_stamp(&s->bus, msg.timestamp_us);
        if (status != VIN_OK)
            return status;
        if (n != msg.len || n > 8 || (msg.id & CAN_RTR_FLAG))
            return VIN_INVALID;
        if (!vin_can_diagnostic(msg.id))
            continue;
        if ((int32_t)(s->bus.rx_us - s->sent_us) <= 0)
            return VIN_CONFLICT;
        if (n != 8)
            return VIN_INVALID;
        frame->id = msg.id;
        frame->dlc = (uint8_t)n;
        return VIN_OK;
    }
    return VIN_IO_ERROR;
}

static vin_status_t feed(scan_t *s, responder_t *r, struct can_frame *frame) {
    if (r->complete || r->unsupported)
        return VIN_CONFLICT;
    if ((int32_t)(s->bus.rx_us - r->after) <= 0)
        return VIN_CONFLICT;
    int64_t received = vin_can_at(s->bus.rx_us);
    if (r->pending && received >= s->pending_until)
        return VIN_TIMEOUT;
    if (r->rx.state == ISOTP_RX_CF && received >= gap_deadline(r))
        return VIN_INVALID;
    if (!r->pending && !r->rx.offset && received >= s->reply_until)
        return VIN_CONFLICT;

    if (frame->data[0] == 3 && frame->data[1] == 0x7f &&
        frame->data[2] == (s->uds ? 0x22 : 0x09)) {
        if (r->rx.offset)
            return VIN_INVALID;
        uint8_t code = frame->data[3];
        if (code == 0x78) {
            /* Fixed cap from TX; repeated 78 never renews it. */
            r->pending = true;
            return VIN_OK;
        }
        if (code != 0x11 && code != 0x12 && code != 0x31)
            return VIN_UNAVAILABLE;
        r->pending = false;
        r->unsupported = true;
        return VIN_OK;
    }
    isotp_segment_t segment;
    int rc = isotp_rx_feed(&r->rx, frame, s->bus.rx_us, &segment);
    if (rc <= ISOTP_IGNORED || segment.replaced || segment.padding_error)
        return VIN_INVALID;
    bool shape = s->uds ? uds_can_vin_shape(r->data, r->rx.total)
                        : r->rx.total == OBD_CAN_VIN_SIZE &&
                              !memcmp(r->data, "\x49\x02\x01", 3);
    if (!shape)
        return VIN_INVALID;
    if (rc == ISOTP_COMPLETE) {
        r->pending = false;
        r->complete = true;
        return VIN_OK;
    }
    if (segment.started) {
        struct can_frame fc;
        if (isotp_rx_flow_control(
                &r->rx, &fc, (uint32_t)esp_timer_get_time()) != ISOTP_FRAME)
            return VIN_INVALID;
        vin_status_t status = vin_can_send(&s->bus, &fc, false);
        if (status != VIN_OK)
            return status;
        r->after = s->bus.tx_us;
        if (isotp_rx_confirm(&r->rx, true, r->after))
            return VIN_INVALID;
    }
    return VIN_OK;
}

static vin_status_t finish(const scan_t *s, vin_result_t *out) {
    vin_result_t candidate = {0};
    bool found = false;
    for (size_t i = 0; i < s->count; ++i) {
        const responder_t *r = &s->responders[i];
        if (r->unsupported)
            continue;
        if (r->pending)
            return VIN_TIMEOUT;
        if (!r->complete)
            return VIN_INVALID;
        vin_result_t other;
        vin_status_t status =
            s->uds ? uds_can_vin_decode(r->data, r->rx.total, &other)
                   : obd_can_vin_decode(r->data, r->rx.total, &other);
        if (status != VIN_OK)
            return status;
        if (found && memcmp(candidate.text, other.text, VIN_TEXT_SIZE))
            return VIN_CONFLICT;
        candidate = other;
        found = true;
    }
    if (!found)
        return VIN_ABSENT;
    *out = candidate;
    return VIN_OK;
}

static vin_status_t request(scan_t *s, uint32_t tx, vin_result_t *out) {
    memset(s->responders, 0, sizeof(s->responders));
    s->count = 0;
    bool extended = (tx & CAN_EFF_FLAG) != 0;
    bool functional = tx == 0x7df || tx == (CAN_EFF_FLAG | 0x18db33f1u);
    struct can_frame frame = {.id = tx, .dlc = 8, .data = {2, 9, 2}};
    if (s->uds)
        memcpy(frame.data, "\x03\x22\xf1\x90", 4);
    vin_status_t status = vin_can_send(&s->bus, &frame, true);
    if (status != VIN_OK)
        return status;
    s->sent_us = s->bus.tx_us;
    s->reply_until = vin_can_at(s->sent_us) + REPLY_US;
    s->pending_until = vin_can_at(s->sent_us) + PENDING_US;
    for (;;) {
        struct can_frame reply;
        status = receive(s, &reply, next_deadline(s));
        if (status == VIN_ABSENT) {
            int64_t now = esp_timer_get_time();
            bool active = false;
            for (size_t i = 0; i < s->count; ++i) {
                responder_t *r = &s->responders[i];
                if (r->complete || r->unsupported)
                    continue;
                if (r->pending && now >= s->pending_until)
                    return VIN_TIMEOUT;
                if (r->rx.state != ISOTP_RX_IDLE &&
                    isotp_rx_check_timeout(&r->rx, (uint32_t)now))
                    return VIN_INVALID;
                active |= r->pending || r->rx.state != ISOTP_RX_IDLE;
            }
            if (now >= s->reply_until && !active)
                return finish(s, out);
            continue;
        }
        if (status != VIN_OK)
            return status;
        uint32_t target = physical(reply.id, extended);
        if (!target || (!functional && target != tx))
            return VIN_CONFLICT;
        size_t slot = 0;
        while (slot < s->count &&
               s->responders[slot].rx.config.rx_id != reply.id)
            ++slot;
        if (slot == s->count) {
            if (s->count == MAX_RESPONDERS ||
                vin_can_at(s->bus.rx_us) >= s->reply_until)
                return VIN_CONFLICT;
            responder_t *r = &s->responders[s->count++];
            r->after = s->sent_us;
            isotp_config_t cfg = isotp_config_default(target, reply.id);
            if (isotp_rx_init(&r->rx, &cfg, r->data, sizeof(r->data)))
                return VIN_IO_ERROR;
        }
        status = feed(s, &s->responders[slot], &reply);
        if (status != VIN_OK)
            return status;
    }
}

static vin_status_t read_can(const vin_can_observation_t *seen,
                             vin_result_t *out, bool uds) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !seen || (seen->bitrate != 500000 && seen->bitrate != 250000))
        return VIN_INVALID;
    scan_t scan = {.uds = uds};
    vin_status_t status = vin_can_init(&scan.bus, &seen->owner, seen->deadline);
    if (status != VIN_OK)
        return status;
    status = vin_can_open(&scan.bus, seen->bitrate, false);
    if (status != VIN_OK)
        return status;
    vin_result_t candidate = {0};
    status = request(&scan, 0x7df, &candidate);
    if (status == VIN_ABSENT)
        status = request(&scan, CAN_EFF_FLAG | 0x18db33f1u, &candidate);
    if (uds) {
        /* Bounded engine targets from the existing OpenDIAG profiles.
         * 0E/11 are Honda 500 kbit/s endpoints, never guessed at 250. */
        static const struct {
            uint32_t id;
            bool only_500;
        } targets[] = {{0x7e0, false},
                       {CAN_EFF_FLAG | 0x18da0ef1u, true},
                       {CAN_EFF_FLAG | 0x18da10f1u, false},
                       {CAN_EFF_FLAG | 0x18da11f1u, true}};
        for (size_t i = 0;
             status == VIN_ABSENT && i < sizeof(targets) / sizeof(targets[0]);
             ++i) {
            if (seen->bitrate == 250000 && targets[i].only_500)
                continue;
            status = request(&scan, targets[i].id, &candidate);
        }
    }
    status = vin_can_close(&scan.bus, status);
    if (status == VIN_OK)
        *out = candidate;
    return status;
}

vin_status_t obd_can_read(const vin_can_observation_t *seen,
                          vin_result_t *out) {
    return read_can(seen, out, false);
}

vin_status_t uds_can_read(const vin_can_observation_t *seen,
                          vin_result_t *out) {
    return read_can(seen, out, true);
}
