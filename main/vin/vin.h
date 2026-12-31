/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stddef.h>
#include <stdint.h>

enum { VIN_LENGTH = 17, VIN_TEXT_SIZE = VIN_LENGTH + 1, VIN_FIELD_MAX = 21 };

typedef enum {
    VIN_OK,
    VIN_NO_ENGINE,
    VIN_MISSING,
    VIN_UNAVAILABLE,
    VIN_INVALID,
    VIN_NEEDS_CORRECTION,
    VIN_CANCELLED,
    VIN_IO_ERROR,
    VIN_BUSY,
} vin_status_t;

typedef struct {
    char text[VIN_TEXT_SIZE];
} vin_result_t;

/* Classic HDS initial-entry checks. The input is a counted field, not a
 * string; only a complete, checked VIN is copied to the result. */
vin_status_t vin_decode(const uint8_t *field, size_t length, vin_result_t *out);
const char *vin_status_name(vin_status_t status);
