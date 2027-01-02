/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stddef.h>
#include <stdint.h>

enum { VIN_LENGTH = 17, VIN_TEXT_SIZE = VIN_LENGTH + 1, VIN_FIELD_MAX = 21 };

typedef enum {
    VIN_OK,
    VIN_NO_ENGINE, /* HDS completed a clean search with no eligible engine. */
    VIN_MISSING,
    VIN_UNAVAILABLE,
    VIN_INVALID,
    VIN_NEEDS_CORRECTION,
    VIN_CANCELLED,
    VIN_IO_ERROR,
    VIN_BUSY,
    VIN_UNRESOLVED,
    VIN_CONFLICT,
    VIN_TIMEOUT,
    VIN_ABSENT,  /* Generic reader completed only clean empty/unsupported
                    exchanges. */
    VIN_CONTACT, /* Classic HDS could not confirm vehicle power. */
    VIN_GATEWAY, /* Confirmed CAN gateway, no engine identified. */
} vin_status_t;

typedef struct {
    char text[VIN_TEXT_SIZE];
} vin_result_t;

/* Classic initial text and digit checks, with a VIN-alphabet publication
 * gate. The input is a counted field, not a string. Printable correction
 * text is never copied out as a successful electronic VIN. */
vin_status_t vin_decode(const uint8_t *field, size_t length, vin_result_t *out);
const char *vin_status_name(vin_status_t status);
