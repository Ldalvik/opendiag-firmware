/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_can_vin.h"

#include <string.h>

vin_status_t obd_can_vin_decode(const uint8_t *pdu, size_t length,
                                vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !pdu || length != OBD_CAN_VIN_SIZE ||
        memcmp(pdu, "\x49\x02\x01", 3))
        return VIN_INVALID;
    return vin_decode(pdu + 3, VIN_LENGTH, out);
}
