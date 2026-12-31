/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin.h"

/* Completed classic operations only. UNAVAILABLE is a clean exhausted read
 * or terminal service failure; partial transfers and local faults are errors.
 * read returns bytes after the positive service and DID, bounded by capacity
 * (at most VIN_FIELD_MAX). length must not exceed that capacity.
 * Unused output bytes are zero. The transport still consumes the whole PDU.
 * classify OK means the exchange completed, including terminal negatives;
 * it supplies no engine classification or vehicle-selection commitment. */
typedef struct {
    void *ctx;
    vin_status_t (*inventory)(void *ctx, uint8_t *addresses, size_t capacity,
                              size_t *count);
    vin_status_t (*read)(void *ctx, uint8_t address, uint16_t did,
                         uint8_t *data, size_t capacity, size_t *length);
    vin_status_t (*classify)(void *ctx, uint8_t address);
} honda_can_vin_io_t;

vin_status_t honda_can_vin_decode(const uint8_t *field, size_t length,
                                  vin_result_t *out);
/* One fresh classic search; no retained tags or interactive retry state. */
vin_status_t honda_can_vin_read(const honda_can_vin_io_t *io,
                                vin_result_t *out);
