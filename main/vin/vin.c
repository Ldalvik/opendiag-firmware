/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin.h"

#include <stdbool.h>
#include <string.h>

vin_status_t vin_decode(const uint8_t *field, size_t length,
                        vin_result_t *out) {
    if (!out)
        return VIN_INVALID;
    memset(out, 0, sizeof(*out));
    if (!field || length > VIN_FIELD_MAX)
        return VIN_INVALID;

    bool different = false, alphabet = true;
    for (size_t i = 0; i < length; ++i) {
        if (field[i] < 32 || field[i] > 126)
            return VIN_INVALID;
        different |= field[i] != field[0];
        unsigned c = field[i];
        alphabet &= (c >= '0' && c <= '9') ||
                    (c >= 'A' && c <= 'Z' && c != 'I' && c != 'O' && c != 'Q');
    }
    /* Classic printable text can be offered for correction. Publishing a
     * VIN also requires its alphabet; the digit routine alone is permissive. */
    if (length != VIN_LENGTH || !different || !alphabet)
        return VIN_NEEDS_CORRECTION;

    /* VEHICLE.APP NEWVIN.CheckDigit, after the initial text checks. */
    static const uint8_t weights[VIN_LENGTH] = {8, 7, 6, 5, 4, 3, 2, 10, 0,
                                                9, 8, 7, 6, 5, 4, 3, 2};
    unsigned sum = 0;
    for (size_t i = 0; i < VIN_LENGTH; ++i) {
        unsigned c = field[i], value = 0;
        if (c >= '0' && c <= '9')
            value = c - '0';
        else if (c >= 'A' && c <= 'H')
            value = c - 'A' + 1;
        else if (c >= 'J' && c <= 'R')
            value = c - 'J' + 1;
        else if (c >= 'S' && c <= 'Z')
            value = c - 'S' + 2;
        sum += value * weights[i];
    }
    unsigned digit = field[8] == 'X' ? 10u : (unsigned)field[8] - '0';
    if (digit != sum % 11)
        return VIN_NEEDS_CORRECTION;
    memcpy(out->text, field, VIN_LENGTH);
    return VIN_OK;
}

const char *vin_status_name(vin_status_t status) {
    static const char *const names[] = {
        [VIN_OK] = "VIN read successfully",
        [VIN_NO_ENGINE] = "No supported engine identified",
        [VIN_MISSING] = "Engine reports no VIN",
        [VIN_UNAVAILABLE] = "VIN read unavailable",
        [VIN_INVALID] = "Invalid or incomplete VIN reply",
        [VIN_NEEDS_CORRECTION] = "VIN needs manual correction",
        [VIN_CANCELLED] = "VIN read cancelled or terminal disconnected",
        [VIN_IO_ERROR] = "VIN transport or cleanup failed",
        [VIN_BUSY] = "Vehicle bus is already in use",
        [VIN_UNRESOLVED] = "Honda CAN system blocks K-Line discovery",
        [VIN_CONFLICT] = "Conflicting or stale diagnostic traffic",
        [VIN_TIMEOUT] = "VIN read timed out",
        [VIN_ABSENT] = "No OBD VIN response",
        [VIN_CONTACT] = "Check vehicle power, cable and ignition, then retry",
        [VIN_GATEWAY] = "CAN gateway detected. No engine ECU identified."};
    return (unsigned)status < sizeof(names) / sizeof(names[0]) && names[status]
               ? names[status]
               : "VIN read failed";
}
