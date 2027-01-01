/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_vin_records.h"

#include <string.h>

vin_status_t obd_vin_record(obd_vin_records_t *vin, bool kwp, const uint8_t *p,
                            size_t size) {
    if (!vin || !p || size < 3)
        return VIN_INVALID;
    if (vin->complete)
        return VIN_CONFLICT;
    if (size == 3 && p[0] == 0x7f && p[1] == 9)
        return VIN_UNAVAILABLE;
    if (p[0] != 0x49 || p[1] != 2 || !p[2])
        return VIN_INVALID;
    unsigned next = vin->records + 1;
    if (p[2] != next)
        return p[2] < next ? VIN_CONFLICT : VIN_INVALID;
    if (kwp && next == 1 && size == 3 + VIN_LENGTH) {
        memcpy(vin->field, p + 3, VIN_LENGTH);
        vin->complete = true;
    } else {
        /* Five four-byte records begin with three zero padding bytes. */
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

vin_status_t obd_vin_finish(const obd_vin_records_t *vin, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!vin || !out)
        return VIN_INVALID;
    if (!vin->complete)
        return vin->records ? VIN_INVALID : VIN_ABSENT;
    return vin_decode(vin->field, VIN_LENGTH, out);
}
