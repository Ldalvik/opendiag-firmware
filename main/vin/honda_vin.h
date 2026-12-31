/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "kline_honda_codec.h"
#include "vin.h"

/* read supplies complete, checked raw replies including the checksum.
 * A miss must be a completed transfer, never an ambiguous transport fault. */
typedef struct {
    void *ctx;
    bool (*current)(void *ctx);
    honda_transfer_t (*start)(void *ctx, unsigned slot);
    honda_transfer_t (*read)(void *ctx, const uint8_t *request, size_t length,
                             uint8_t *reply, size_t capacity, size_t *received,
                             unsigned sends);
    bool (*select)(void *ctx, honda_profile_t profile, unsigned slot);
    bool (*stop)(void *ctx, honda_stop_t stop);
    bool (*delay)(void *ctx, unsigned ms);
    bool (*finish)(void *ctx);
} honda_vin_io_t;

/* Consumes one fresh Honda session, including cleanup on every exit. */
vin_status_t honda_vin_read(const honda_vin_io_t *io, vin_result_t *out);

/* Complete E2 frame, including the received checksum. */
vin_status_t honda_vin_decode(const uint8_t *reply, size_t length,
                              vin_result_t *out, bool *pending);
