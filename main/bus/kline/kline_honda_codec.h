/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "kline_codec.h"

/* Honda link profiles. Identification chooses a profile above the driver;
 * the worker only starts and maintains that protocol session. */
typedef enum { HONDA_FI, HONDA_PFI, HONDA_DIE, HONDA_PDI } honda_profile_t;
/* A completed provider miss is distinct from a broken transport. */
typedef enum { HONDA_REPLY, HONDA_MISS, HONDA_ERROR } honda_transfer_t;

/* HDS StopComms and Method5 update different start flags. Method5 always
 * sends one stop request; StopComms uses the selected profile's stop policy. */
typedef enum { HONDA_STOP_COMMS, HONDA_STOP_METHOD5 } honda_stop_t;

enum {
    HONDA_PACKET_MAX = 27,
    HONDA_WAKE_FI = 0,
    HONDA_WAKE_PDI,
    HONDA_WAKE_PFI_FIRST,
};

/* Initial FI, replacement PDI, then PFI variants 1, 2, 3, 5 and 6. */
static const uint8_t honda_wakes[][5] = {
    {0x20, 5, 0, 2, 0xd9}, {0xfe, 4, 0x34, 0xca}, {0xfe, 4, 0x31, 0xcd},
    {0xfe, 4, 0x32, 0xcc}, {0xfe, 4, 0x36, 0xc8}, {0xfe, 4, 0x3f, 0xbf},
    {0xfe, 4, 0x3c, 0xc2},
};
enum { HONDA_WAKE_COUNT = sizeof(honda_wakes) / sizeof(honda_wakes[0]) };

static const uint8_t honda_query[] = {0x68, 0x6a, 0xf1, 1, 0, 0xc4};
static const uint8_t honda_return[] = {0x68, 0x6a, 0xf5, 0xaf, 0xbf, 0xb3,
                                       0xb2, 0xc1, 0xdb, 0xb3, 0xe9};
static const uint8_t honda_stop[] = {0x2e, 4, 0xf1, 0xdd};

static inline bool honda_checksum_ok(const uint8_t *data, size_t length) {
    if (length < 3)
        return false;
    uint8_t sum = 0;
    for (size_t i = 0; i + 1 < length; ++i)
        sum += data[i];
    return sum == data[length - 1] || (uint8_t)(sum + data[length - 1]) == 0;
}
