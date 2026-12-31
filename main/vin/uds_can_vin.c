/* SPDX-License-Identifier: GPL-3.0-only */
#include "uds_can_vin.h"

#include <string.h>

bool uds_can_vin_shape(const uint8_t prefix[4], size_t length) {
    if (!prefix || length < 20 || length > UDS_CAN_VIN_MAX ||
        memcmp(prefix, "\x62\xf1\x90", 3))
        return false;
    /* Counted Honda storage has 17 VIN bytes and up to three unused slots.
     * Plain fields have exactly 17 bytes, or fixed 19/24-byte storage. */
    if (prefix[3] == VIN_LENGTH)
        return length >= 21 && length <= 24;
    return prefix[3] >= 32 && prefix[3] <= 126 &&
           (length == 20 || length == 22 || length == 27);
}

vin_status_t uds_can_vin_decode(const uint8_t *pdu, size_t length,
                                vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !uds_can_vin_shape(pdu, length))
        return VIN_INVALID;
    bool counted = pdu[3] == VIN_LENGTH;
    /* Counted suffix slots are outside the field. Uncounted storage is
     * accepted only when its entire suffix is zero after full reassembly. */
    if (!counted)
        for (size_t i = 20; i < length; ++i)
            if (pdu[i])
                return VIN_INVALID;
    return vin_decode(pdu + (counted ? 4 : 3), VIN_LENGTH, out);
}
