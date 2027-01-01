/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_j1850.h"

#include "esp_timer.h"
#include "j1850_common.h"
#include "j1850_pwm.h"
#include "j1850_vpw.h"
#include "obd_j1850_vin.h"
#include "vin_byte_bus.h"
#include "vin_time.h"

enum { LISTEN_US = 350000, REPLY_US = 1500000 };

static bool diagnostic(const bus_msg_t *msg) {
    return msg->len >= 4 && j1850_hdr_is_three_byte(msg->data[0]) &&
           (msg->data[1] == 0x6a || msg->data[1] == 0x6b ||
            msg->data[1] == 0xf1);
}

/* A wrong modulation can produce framing errors without a single valid
 * capture. On a known bus, suppressed errors must never look like silence. */
static bool clean(vif_bus_t bus, bool unconfirmed) {
    bus_stats_t stats;
    if (vif_bus_stats(bus, &stats) || stats.rx_dropped || stats.rx_overrun ||
        stats.rx_bad_checksum || stats.tx_echo_bad || stats.tx_echo_missing)
        return false;
    return unconfirmed || !(stats.rx_short || stats.rx_break ||
                            stats.rx_too_long || stats.rx_frame_err);
}

static vin_status_t receive(vin_byte_bus_t *r, bus_msg_t *msg, int64_t until,
                            bool drain) {
    while (vin_byte_current(r)) {
        int64_t now = esp_timer_get_time();
        if (now > until + 20000)
            return VIN_IO_ERROR;
        bool boundary = drain || now >= until;
        vin_status_t status = vin_byte_receive(r, msg, boundary ? 0 : 1);
        if (status == VIN_ABSENT && !boundary)
            continue;
        if (status != VIN_OK)
            return status;
        return j1850_crc_check(msg->data, msg->len) ? VIN_OK : VIN_INVALID;
    }
    return vin_byte_status(r, VIN_CANCELLED);
}

/* A zero-duration observation drains the fresh active claim before TX.
 * Another tester's request or a previous answer blocks our probe. */
static vin_status_t observe(vin_byte_bus_t *r, unsigned duration) {
    int64_t until = esp_timer_get_time() + duration;
    unsigned count = 0;
    for (;;) {
        uint8_t data[J1850_MAX_FRAME];
        bus_msg_t msg;
        bus_msg_init(&msg, data, sizeof(data));
        vin_status_t status = receive(r, &msg, until, count >= 2);
        if (status == VIN_ABSENT) {
            if (!clean(r->bus, duration && !count))
                return VIN_IO_ERROR;
            return duration && count < 2 ? VIN_ABSENT : VIN_OK;
        }
        if (status != VIN_OK)
            return status;
        if (diagnostic(&msg))
            return VIN_CONFLICT;
        if (msg.len >= 4 && vin_time_at(msg.timestamp_us) < until)
            ++count;
    }
}

static vin_status_t collect(vin_byte_bus_t *r, uint32_t sent,
                            vin_result_t *out) {
    obd_j1850_vin_t vin = {0};
    bool pwm = r->bus == VIF_BUS_J1850_PWM;
    int64_t until = vin_time_at(sent) + REPLY_US;
    for (;;) {
        uint8_t data[J1850_MAX_FRAME];
        bus_msg_t msg;
        bus_msg_init(&msg, data, sizeof(data));
        vin_status_t status = receive(r, &msg, until, false);
        if (status == VIN_ABSENT)
            break;
        if (status != VIN_OK)
            return status;
        if (!diagnostic(&msg))
            continue;
        uint32_t age = msg.timestamp_us - sent;
        if (!age || age >= REPLY_US)
            return VIN_CONFLICT;
        status = obd_j1850_vin_feed(&vin, pwm, data, msg.len);
        if (status != VIN_OK)
            return status;
    }
    if (!clean(r->bus, false))
        return VIN_IO_ERROR;
    return obd_j1850_vin_finish(&vin, out);
}

static vin_status_t query(vin_byte_bus_t *r, vin_result_t *out) {
    bool pwm = r->bus == VIF_BUS_J1850_PWM;
    uint32_t duplicate_ms =
        pwm ? J1850_PWM_DUPLICATE_MS : J1850_VPW_DUPLICATE_MS;
    if (vif_bus_param_set(VIF_OWNER_SHELL, r->bus, BUS_P_TX_RETRIES, 0) ||
        vif_bus_param_set(VIF_OWNER_SHELL, r->bus, BUS_P_DUPLICATE_MS,
                          duplicate_ms))
        return VIN_IO_ERROR;
    vin_status_t status = observe(r, 0);
    if (status != VIN_OK)
        return status;
    /* The driver appends the CRC and suppresses the wire echo. */
    uint8_t data[] = {pwm ? 0x61 : 0x68, 0x6a, 0xf1, 9, 2};
    bus_msg_t msg;
    bus_msg_tx(&msg, data, sizeof(data), 0);
    uint32_t sent;
    status = vin_byte_send(r, &msg, 0, 1100000, &sent);
    return status == VIN_OK ? collect(r, sent, out) : status;
}

vin_status_t obd_j1850_read(const vin_owner_t *owner, vin_result_t *out) {
    vin_byte_bus_t reader;
    vin_status_t status = vin_byte_init(&reader, owner, out);
    if (status != VIN_OK)
        return status;
    const vif_bus_cfg_t passive = {.listen_only = true};
    vif_bus_t bus = VIF_BUS_J1850_PWM;
    for (;;) {
        status = vin_byte_open(&reader, bus, &passive);
        if (status != VIN_OK)
            return status;
        status = vin_byte_close(&reader, observe(&reader, LISTEN_US));
        if (status == VIN_OK)
            break;
        if (status != VIN_ABSENT || bus == VIF_BUS_J1850_VPW)
            return status;
        bus = VIF_BUS_J1850_VPW;
    }
    const vif_bus_cfg_t active = {0};
    status = vin_byte_open(&reader, bus, &active);
    if (status != VIN_OK)
        return status;
    vin_result_t candidate = {0};
    status = vin_byte_close(&reader, query(&reader, &candidate));
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
