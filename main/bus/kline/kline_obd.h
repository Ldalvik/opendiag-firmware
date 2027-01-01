/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "bus.h"

typedef enum {
    KLINE_OBD_FAST,
    KLINE_OBD_SLOW,
    KLINE_OBD_RX_EMPTY
} kline_obd_op_t;

/* Private OBD discovery on a fresh claim. The worker validates the complete
 * slow handshake; FAST returns a confirmed StartCommunication TX, leaving
 * its response queued. RX_EMPTY also checks partial bytes and UART faults.
 * Only the waiting caller uses poll/ctx. A timed-out worker retains the
 * permanent generation callback, never the borrowed caller context. */
typedef struct {
    kline_obd_op_t operation;
    uint32_t generation, sequence;
    int64_t deadline_us;
    bool (*current)(uint32_t generation);
    bool (*poll)(void *ctx);
    void *ctx;
    uint32_t tx_end_us, baud;
    uint8_t keys[2];
} kline_obd_call_t;
