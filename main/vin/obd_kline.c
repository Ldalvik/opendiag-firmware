/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_kline.h"

#include "esp_timer.h"
#include "kline_codec.h"
#include "kline_obd.h"
#include "obd_kline_vin.h"
#include "vin_byte_bus.h"
#include "vin_time.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_KLINE

enum { START_REPLY_US = 500000, VIN_REPLY_US = 1500000 };

static int worker(vin_byte_bus_t *r, kline_obd_call_t *call) {
    if (!vin_byte_current(r))
        return BUS_ERR_CANCELLED;
    call->generation = r->owner.generation;
    call->sequence = r->sequence;
    call->deadline_us = r->deadline;
    call->current = r->owner.current;
    call->poll = vin_byte_current;
    call->ctx = r;
    return vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_KLINE_OBD, call, call);
}

static int empty(vin_byte_bus_t *r) {
    kline_obd_call_t call = {.operation = KLINE_OBD_RX_EMPTY};
    return worker(r, &call);
}

/* A zero-wait receive is followed by a worker barrier. A queue alone cannot
 * certify silence while UART bytes or an incomplete frame are still pending. */
static vin_status_t receive(vin_byte_bus_t *r, uint8_t *bytes, size_t capacity,
                            uint32_t after, int64_t until, size_t *length) {
    while (vin_byte_current(r)) {
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool boundary = now >= until;
        bus_msg_t msg;
        bus_msg_init(&msg, bytes, capacity);
        vin_status_t status = vin_byte_receive(r, &msg, boundary ? 0 : 1);
        if (status == VIN_ABSENT) {
            if (!boundary)
                continue;
            int rc = empty(r);
            if (rc != BUS_ERR_RX_PENDING)
                return rc ? vin_byte_status(r, VIN_IO_ERROR) : VIN_ABSENT;
            /* Only this reader consumes the queue. An epoch change must
             * correspond to a frame or a loss indication right now. */
            status = vin_byte_receive(r, &msg, 0);
            if (status == VIN_ABSENT)
                return VIN_IO_ERROR;
        }
        if (status != VIN_OK)
            return status;
        if ((int32_t)(msg.timestamp_us - after) <= 0 ||
            vin_time_at(msg.timestamp_us) >= until)
            return VIN_CONFLICT;
        *length = msg.len;
        return VIN_OK;
    }
    return vin_byte_status(r, VIN_CANCELLED);
}

static bool configure(bus_param_t key, uint32_t value) {
    uint32_t actual;
    return !vif_bus_param_set(OWNER, BUS, key, value) &&
           !vif_bus_param_get(OWNER, BUS, key, &actual) && actual == value;
}

/* StartCommunication admits one engine reply in the entire wake window. */
static vin_status_t fast_reply(vin_byte_bus_t *r, int64_t begin,
                               uint32_t sent) {
    int64_t end = vin_time_at(sent);
    if (end < begin)
        return VIN_CONFLICT;
    int64_t until = end + START_REPLY_US;
    uint8_t bytes[8];
    size_t length;
    vin_status_t status =
        receive(r, bytes, sizeof(bytes), sent, until, &length);
    if (status != VIN_OK)
        return status;
    if ((length != 7 && length != 8) || !kline_frame_ok(bytes, length) ||
        kline_msg_len(bytes, length) != length ||
        bytes[0] != (length == 7 ? 0x83 : 0x80) || bytes[1] != 0xf1 ||
        bytes[2] != 0x10)
        return VIN_INVALID;
    const uint8_t *p = bytes + length - 4;
    if (p[0] == 0x7f && p[1] == KLINE_SVC_START_COMM)
        return VIN_UNAVAILABLE;
    if (p[0] != KLINE_SVC_START_COMM_RESP || p[2] != 0x8f ||
        !kline_obd_keys(p[1], p[2]))
        return VIN_INVALID;
    status = receive(r, bytes, sizeof(bytes), sent, until, &length);
    if (status == VIN_ABSENT)
        return VIN_OK;
    return status == VIN_OK ? VIN_CONFLICT : status;
}

static vin_status_t start(vin_byte_bus_t *r, bool fast, bool *kwp) {
    if (!configure(BUS_P_K_LINE_ONLY, 0))
        return VIN_BUSY;
    if (!configure(BUS_P_PERIODIC_MS, 0) || !configure(BUS_P_TX_RETRIES, 0) ||
        !configure(BUS_P_LOOPBACK, 0) || !configure(BUS_P_CHECKSUM_TX, 0) ||
        !configure(BUS_P_CHECKSUM_RX, 1) ||
        !configure(BUS_P_FIVE_BAUD_MOD, BUS_FIVE_BAUD_STD_INIT) ||
        !configure(BUS_P_KLINE_FRAME_MODE,
                   fast ? BUS_KLINE_FRAME_ISO14230 : BUS_KLINE_FRAME_ISO9141))
        return VIN_IO_ERROR;
    kline_obd_call_t call = {.operation =
                                 fast ? KLINE_OBD_FAST : KLINE_OBD_SLOW};
    int64_t begin = esp_timer_get_time();
    if (worker(r, &call))
        return vin_byte_status(r, VIN_IO_ERROR);
    if (!vin_byte_current(r))
        return vin_byte_status(r, VIN_CANCELLED);
    if (fast) {
        *kwp = true;
        return fast_reply(r, begin, call.tx_end_us);
    }
    if (!kline_obd_keys(call.keys[0], call.keys[1]) || call.baud < 10192 ||
        call.baud > 10608)
        return VIN_INVALID;
    *kwp = call.keys[1] == 0x8f;
    return configure(BUS_P_KLINE_FRAME_MODE, *kwp ? BUS_KLINE_FRAME_ISO14230
                                                  : BUS_KLINE_FRAME_DISCOVERY)
               ? VIN_OK
               : VIN_IO_ERROR;
}

static vin_status_t request(vin_byte_bus_t *r, bool kwp, uint32_t *sent) {
    uint8_t bytes[] = {kwp ? 0xc2 : 0x68, kwp ? 0x33 : 0x6a, 0xf1, 9, 2, 0};
    bytes[5] = kline_checksum(bytes, 5);
    int rc = empty(r);
    if (rc)
        return vin_byte_status(r, rc == BUS_ERR_RX_PENDING ? VIN_CONFLICT
                                                           : VIN_IO_ERROR);
    bus_msg_t msg;
    bus_msg_tx(&msg, bytes, sizeof(bytes), 0);
    return vin_byte_send(r, &msg, BUS_TX_NO_CHECKSUM, 1000000, sent);
}

static vin_status_t read_vin(vin_byte_bus_t *r, bool kwp, vin_result_t *out) {
    uint32_t sent;
    vin_status_t status = request(r, kwp, &sent);
    if (status != VIN_OK)
        return status;
    obd_vin_records_t vin = {0};
    int64_t until = vin_time_at(sent) + VIN_REPLY_US;
    for (;;) {
        uint8_t bytes[25];
        size_t length = 0;
        status = receive(r, bytes, sizeof(bytes), sent, until, &length);
        if (status == VIN_ABSENT)
            return obd_vin_finish(&vin, out);
        if (status != VIN_OK)
            return status;
        status = obd_kline_vin_feed(&vin, kwp, bytes, length);
        if (status != VIN_OK)
            return status;
        if (vin.complete) {
            kline_timing_t timing;
            kline_timing_normal(&timing);
            /* Observe session expiry before releasing the connector. */
            until = vin_time_at(r->received) + timing.p3_max * 1000u;
        }
    }
}

static vin_status_t read_once(vin_byte_bus_t *r, bool fast, vin_result_t *out) {
    vin_status_t status = vin_byte_open(r, BUS, NULL);
    if (status != VIN_OK)
        return status;
    bool kwp = false;
    vin_result_t candidate = {0};
    status = start(r, fast, &kwp);
    if (status == VIN_OK) {
        status = read_vin(r, kwp, &candidate);
        /* An answered fast wake with no VIN must never authorize another
         * initialization. Reserve ABSENT for a silent fast wake. */
        if (fast && status == VIN_ABSENT)
            status = VIN_UNAVAILABLE;
    }
    status = vin_byte_close(r, status);
    if (status == VIN_OK)
        *out = candidate;
    return status;
}

vin_status_t obd_kline_read(const vin_owner_t *owner, vin_result_t *out) {
    vin_byte_bus_t reader;
    vin_status_t status = vin_byte_init(&reader, owner, out);
    if (status != VIN_OK)
        return status;
    status = read_once(&reader, true, out);
    if (status == VIN_ABSENT)
        status = read_once(&reader, false, out);
    return status;
}
