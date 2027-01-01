/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_kline_vin.h"

#include "kline_codec.h"

vin_status_t obd_kline_vin_feed(obd_vin_records_t *vin, bool kwp,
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
    return obd_vin_record(vin, kwp, frame + header, length - header - 1);
}
