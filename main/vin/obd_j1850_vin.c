/* SPDX-License-Identifier: GPL-3.0-only */
#include "obd_j1850_vin.h"

#include <string.h>

vin_status_t obd_j1850_vin_feed(obd_j1850_vin_t *s, bool pwm,
                                const uint8_t *frame, size_t length) {
    if (!s || !frame)
        return VIN_INVALID;
    if (length < 7 || frame[0] != (pwm ? 0x41 : 0x48) || frame[1] != 0x6b ||
        frame[2] == 0xf1 || frame[2] == 0xff)
        return VIN_CONFLICT;

    unsigned i = 0;
    while (i < s->count && s->sources[i].address != frame[2])
        ++i;
    if (i == OBD_J1850_MAX_SOURCES)
        return VIN_CONFLICT;
    if (i == s->count)
        s->sources[s->count++].address = frame[2];
    return obd_vin_record(&s->sources[i].vin, false, frame + 3, length - 4);
}

vin_status_t obd_j1850_vin_finish(const obd_j1850_vin_t *s, vin_result_t *out) {
    if (!out)
        return VIN_INVALID;
    *out = (vin_result_t){0};
    if (!s)
        return VIN_INVALID;
    if (!s->count)
        return VIN_ABSENT;

    /* Validate each responder in arrival order before comparing it to the
     * first. A partial or invalid reply must retain its own error. */
    vin_result_t candidate;
    for (unsigned i = 0; i < s->count; ++i) {
        const obd_vin_records_t *vin = &s->sources[i].vin;
        vin_status_t status = obd_vin_finish(vin, &candidate);
        if (status != VIN_OK)
            return status;
        if (i && memcmp(vin->field, s->sources[0].vin.field, VIN_LENGTH))
            return VIN_CONFLICT;
    }
    *out = candidate;
    return VIN_OK;
}
