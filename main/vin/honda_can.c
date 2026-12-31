/* SPDX-License-Identifier: GPL-3.0-only */
#include "honda_can.h"

#include <string.h>
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_bus.h"
#include "honda_can_vin.h"
#include "isotp.h"
#include "vif.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_CAN
#define RX_BASE (CAN_EFF_FLAG | 0x18daf100u)
#define TX_BASE (CAN_EFF_FLAG | 0x18da00f1u)

/* Fresh direct test.dll profile: RAW304 reads 350 ms; methods 300/310
 * start at 100 ms. First frame and RC78 change the message wait, separately
 * from the ISO-TP inter-frame timer. Each empty operation allows three sends.
 */
enum { INITIAL_US = 100000, MESSAGE_US = 1750000, PENDING_US = 5000000 };

typedef struct {
    vin_owner_t owner;
    bool claimed, cancelled, timed_out;
    int64_t deadline;
    uint32_t sequence, rx_us, tx_us, request_us;
} session_t;

static bool current(session_t *s) {
    if (!s->cancelled) {
        s->timed_out = esp_timer_get_time() >= s->deadline;
        s->cancelled = s->timed_out || vif_shell_abort_pending() ||
                       !s->owner.current(s->owner.generation) ||
                       !s->owner.poll(s->owner.ctx);
    }
    return !s->cancelled;
}

static bool active(session_t *s) {
    return current(s) && !can_bus_aux() && vif_bus_is_open(OWNER, BUS);
}

static vin_status_t failure(session_t *s, vin_status_t status) {
    if (!current(s))
        return s->timed_out ? VIN_TIMEOUT : VIN_CANCELLED;
    return can_bus_aux() ? VIN_CANCELLED : status;
}

/* Driver timestamps wrap independently of the 64-bit scan deadline. */
static int64_t at(uint32_t stamp) {
    int64_t now = esp_timer_get_time();
    return now - ((uint32_t)now - stamp);
}

static vin_status_t close_session(session_t *s, vin_status_t status) {
    if (s->claimed) {
        if (vif_bus_current(OWNER, BUS) != BUS)
            return failure(s, VIN_IO_ERROR);
        if (vif_bus_close(OWNER, BUS) != ESP_OK)
            return failure(s, VIN_IO_ERROR);
        s->claimed = false;
    }
    return failure(s, status);
}

static vin_status_t open_session(session_t *s, bool listen_only) {
    if (!current(s))
        return failure(s, VIN_CANCELLED);
    if (can_bus_aux() || vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return VIN_BUSY;
    const vif_bus_cfg_t cfg = {.bitrate = 500000,
                               .manual_recovery = true,
                               .listen_only = listen_only,
                               .single_shot = true};
    s->sequence = 0;
    s->rx_us = (uint32_t)esp_timer_get_time();
    esp_err_t error = vif_bus_open(OWNER, BUS, &cfg);
    if (error == ESP_OK) {
        s->claimed = true;
        return VIN_OK;
    }
    /* Only this open could have created a retained shell reservation. */
    s->claimed = vif_bus_current(OWNER, BUS) == BUS;
    return close_session(s, error == ESP_ERR_INVALID_STATE && !s->claimed
                                ? VIN_BUSY
                                : VIN_IO_ERROR);
}

static bool diagnostic(uint32_t id) {
    uint32_t address = id & CAN_EFF_MASK;
    if (!(id & CAN_EFF_FLAG))
        return address >= 0x7df && address <= 0x7ef;
    return (address & 0x1fff0000u) == 0x18da0000u ||
           (address & 0x1fff0000u) == 0x18db0000u;
}

enum receive_mode { MONITOR, INVENTORY, RESPONSE };

/* NO_ENGINE means an empty receive window, never a completed scan result.
 * A queued frame may meet a window by its wire timestamp, but a busy queue
 * cannot keep the task draining indefinitely. RAW304 has its own pass filter.
 */
static vin_status_t receive(session_t *s, struct can_frame *frame,
                            int64_t until, enum receive_mode mode) {
    bool traffic = false;
    for (unsigned drained = 0; drained < 4096;) {
        if (!active(s))
            return failure(s, VIN_IO_ERROR);
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool drain = now >= until || (mode == MONITOR && traffic);
        bus_msg_t msg;
        bus_msg_init(&msg, frame->data, sizeof(frame->data));
        int n = vif_bus_recv(OWNER, BUS, &msg, drain ? 0 : 1);
        if (n == BUS_ERR_TIMEOUT) {
            if (drain)
                return traffic ? VIN_OK : VIN_NO_ENGINE;
            continue;
        }
        ++drained;
        now = esp_timer_get_time();
        if (n < 0 || msg.status || msg.sequence != s->sequence + 1)
            return VIN_IO_ERROR;
        s->sequence = msg.sequence;
        if (mode == INVENTORY && (msg.id & ~0xffu) != RX_BASE)
            continue;
        if ((int32_t)(msg.timestamp_us - s->rx_us) < 0 ||
            (int32_t)((uint32_t)now - msg.timestamp_us) < 0)
            return VIN_CONFLICT;
        s->rx_us = msg.timestamp_us;
        if (n != msg.len || n > 8 || (msg.id & CAN_RTR_FLAG)) {
            if (mode == MONITOR && !diagnostic(msg.id))
                continue;
            return VIN_INVALID;
        }
        if (!diagnostic(msg.id)) {
            uint32_t mask =
                (msg.id & CAN_EFF_FLAG) ? CAN_EFF_MASK : CAN_SFF_MASK;
            if (mode == MONITOR && n > 0 && !(msg.id & ~(mask | CAN_EFF_FLAG)))
                traffic = true;
            continue;
        }
        if (mode == MONITOR || (int32_t)(s->rx_us - s->request_us) <= 0 ||
            at(s->rx_us) >= until)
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
    bus_msg_t msg;
    bus_msg_tx(&msg, frame->data, frame->dlc, frame->id);
    int64_t start = esp_timer_get_time();
    while (active(s) && esp_timer_get_time() - start < 250000) {
        /* Service requests must not overtake unread diagnostics. RX may
         * race this drain: admission checks the processed sequence atomically.
         * FC is inside an existing exchange, where other functional replies
         * may already be queued and must remain available to the collector. */
        if (request) {
            struct can_frame queued;
            vin_status_t status =
                receive(s, &queued, esp_timer_get_time(), MONITOR);
            if (status != VIN_NO_ENGINE && status != VIN_OK)
                return status;
        }
        uint32_t flags = BUS_TX_WAIT_DONE | (request ? BUS_TX_CHECK_RX : 0);
        if (vif_bus_submit(OWNER, BUS, &msg, flags, s->sequence))
            return VIN_IO_ERROR;
        bool retry_admission = false;
        while (active(s) && esp_timer_get_time() - start < 250000) {
            bus_tx_result_t tx;
            if (!vif_bus_tx_poll(OWNER, BUS, &tx) || !tx.complete) {
                vTaskDelay(1);
                continue;
            }
            if (request && tx.status == BUS_ERR_RX_PENDING && !tx.started &&
                !tx.ended) {
                retry_admission = true;
                break; /* No wire attempt and no HDS retry was consumed. */
            }
            if (tx.status || !tx.started || !tx.ended)
                return VIN_IO_ERROR;
            if ((int32_t)(tx.started_us - (uint32_t)start) < 0 ||
                (int32_t)(tx.ended_us - tx.started_us) < 0 ||
                (int32_t)((uint32_t)esp_timer_get_time() - tx.ended_us) < 0)
                return VIN_CONFLICT;
            s->tx_us = tx.ended_us;
            if (request)
                s->request_us = tx.ended_us;
            return VIN_OK;
        }
        if (!retry_admission)
            break;
    }
    vif_bus_tx_cancel(OWNER, BUS);
    vif_bus_tx_wait(OWNER, BUS);
    return failure(s, VIN_IO_ERROR);
}

static vin_status_t inventory(void *ctx, uint8_t *addresses, size_t capacity,
                              size_t *count) {
    session_t *s = ctx;
    struct can_frame frame;
    vin_status_t status = receive(s, &frame, esp_timer_get_time(), MONITOR);
    if (status != VIN_NO_ENGINE && status != VIN_OK)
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
    return isotp_rx_confirm(rx, true, s->tx_us) ? VIN_INVALID : VIN_OK;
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
    int64_t until = at(s->tx_us) + INITIAL_US;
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
        if (rx.state == ISOTP_RX_CF && (int32_t)(s->rx_us - s->tx_us) <= 0)
            return VIN_CONFLICT;
        bool single = frame.data[0] >= 1 && frame.data[0] <= 7;
        if (!rx.offset && single &&
            ((frame.data[0] == 3 && frame.data[1] == 0x7f &&
              frame.data[2] != 0x22) ||
             (frame.data[1] >= 0x40 && frame.data[1] < 0x7f &&
              frame.data[1] != 0x62))) {
            until = at(s->rx_us) + INITIAL_US;
            pending = false;
            continue;
        }
        if (!memcmp(frame.data, "\x03\x7f\x22", 3)) {
            if (rx.offset)
                return VIN_INVALID;
            if (frame.data[3] == 0x78) {
                until = at(s->rx_us) + PENDING_US;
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
        int rc = isotp_rx_feed(&rx, &frame, s->rx_us, &segment);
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
            until = at(s->rx_us) + (pending ? PENDING_US : MESSAGE_US);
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
        int64_t until = at(s->tx_us) + INITIAL_US;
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
                until = at(s->rx_us) + PENDING_US;
                pending = true;
                continue;
            }
            if (single && (done || (frame.id != source && !rx.offset))) {
                until = at(s->rx_us) + INITIAL_US;
                pending = false;
            }
            if (frame.id != source) {
                aggregate |= positive;
                continue;
            }
            if (rx.state == ISOTP_RX_CF && (int32_t)(s->rx_us - s->tx_us) <= 0)
                return VIN_CONFLICT;
            if (done) {
                if (single && (positive || frame.data[1] != 0x41))
                    continue;
                return VIN_CONFLICT;
            }
            isotp_segment_t segment;
            int rc = isotp_rx_feed(&rx, &frame, s->rx_us, &segment);
            if (rc <= ISOTP_IGNORED || segment.replaced ||
                segment.padding_error)
                return VIN_INVALID;
            if (segment.started)
                service = segment.data[0];
            if (rc == ISOTP_COMPLETE) {
                until = at(s->rx_us) + INITIAL_US;
                pending = false;
                if (service != 0x41) {
                    isotp_rx_init(&rx, &cfg, NULL, ISOTP_MAX_PAYLOAD);
                    continue;
                }
                if (rx.total < 2)
                    return VIN_INVALID;
                done = true;
            } else if (segment.started) {
                until = at(s->rx_us) + (pending ? PENDING_US : MESSAGE_US);
                status = flow_control(s, &rx);
                if (status != VIN_OK)
                    return status;
            }
        }
    }
    return VIN_OK;
}

vin_status_t honda_can_read(const vin_owner_t *owner, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!owner || !owner->current || !owner->poll || !out)
        return VIN_INVALID;
    session_t session = {.owner = *owner,
                         .deadline = esp_timer_get_time() + 60000000};
    vin_status_t status = open_session(&session, true);
    if (status != VIN_OK)
        return status;
    struct can_frame frame;
    status = receive(&session, &frame, esp_timer_get_time() + 350000, MONITOR);
    status = close_session(&session, status);
    if (status != VIN_OK)
        return status;
    status = open_session(&session, false);
    if (status != VIN_OK)
        return status;
    const honda_can_vin_io_t io = {.ctx = &session,
                                   .inventory = inventory,
                                   .read = read_did,
                                   .classify = classify};
    vin_result_t candidate = {0};
    status = honda_can_vin_read(&io, &candidate);
    status = close_session(&session, status);
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
