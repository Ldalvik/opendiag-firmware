/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "kline_honda_codec.h"

typedef enum {
    KLINE_HONDA_START,
    KLINE_HONDA_READ,
    KLINE_HONDA_SELECT,
    KLINE_HONDA_STOP,
    KLINE_HONDA_DELAY,
} kline_honda_op_t;

/* Local shell operation; never forwarded from the J2534 wire. The worker
 * copies this request and may call current after the ioctl times out.
 * Only the waiting owner task calls poll with the borrowed context. */
typedef struct {
    kline_honda_op_t operation;
    uint32_t generation;
    bool (*current)(uint32_t generation);
    bool (*poll)(void *ctx);
    void *ctx;
    unsigned slot, sends, delay_ms;
    honda_profile_t profile;
    honda_stop_t stop;
    uint8_t request[KLINE_MAX_MSG], reply[KLINE_MAX_MSG];
    size_t length, received;
    honda_transfer_t result;
} kline_honda_call_t;
