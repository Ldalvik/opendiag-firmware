/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_kline_vin.h"

#include <string.h>
#include "kline_codec.h"

vin_status_t obd_kline_vin_feed(obd_kline_vin_t *vin, bool kwp,
                                const uint8_t *frame, size_t length) {
    if (!vin || !frame || length < 7 || length > 25 ||
        !kline_frame_ok(frame, length))
        return VIN_INVALID;
    if (vin->complete)
        return VIN_CONFLICT;
    size_t header = 3;
    if (kwp) {
        if (kline_addr_mode(frame[0]) != KLINE_ADDR_PHYSICAL ||
            frame[1] != 0xf1 || kline_msg_len(frame, length) != length)
            return VIN_INVALID;
        if (!(frame[0] & 0x3f))
            ++header;
    } else if (frame[0] != KLINE_FMT_CARB_RESP ||
               frame[1] != KLINE_CARB_TESTER_ADDR ||
               length > KLINE_CARB_MAX_MSG)
        return VIN_INVALID;
    if (frame[2] != 0x10)
        return VIN_CONFLICT;
    const uint8_t *p = frame + header;
    size_t size = length - header - 1;
    if (size == 3 && p[0] == 0x7f && p[1] == 9)
        return VIN_UNAVAILABLE;
    if (size < 3 || p[0] != 0x49 || p[1] != 2 || !p[2])
        return VIN_INVALID;
    unsigned next = vin->records + 1;
    if (p[2] != next)
        return p[2] < next ? VIN_CONFLICT : VIN_INVALID;
    if (kwp && next == 1 && size == 20) {
        memcpy(vin->field, p + 3, VIN_LENGTH);
        vin->complete = true;
    } else {
        if (size != 7 || next > 5)
            return VIN_INVALID;
        if (next == 1) {
            if (p[3] || p[4] || p[5])
                return VIN_INVALID;
            vin->field[0] = p[6];
        } else
            memcpy(vin->field + 1 + (next - 2) * 4, p + 3, 4);
        vin->complete = next == 5;
    }
    ++vin->records;
    return VIN_OK;
}

vin_status_t obd_kline_vin_finish(const obd_kline_vin_t *vin,
                                  vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!vin || !out)
        return VIN_INVALID;
    if (!vin->complete)
        return vin->records ? VIN_INVALID : VIN_ABSENT;
    return vin_decode(vin->field, VIN_LENGTH, out);
}
