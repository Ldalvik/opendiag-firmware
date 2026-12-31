/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "kline_honda_codec.h"

/* Classic HDS identification and pre-VIN application requests. */
static const uint8_t honda_fi_id[] = {0x20, 5, 0x78, 5, 0x5e};
static const uint8_t honda_die_id[] = {0x25, 6, 0x80, 0x4b, 5, 5};
static const uint8_t honda_pfi_id[] = {0x25, 7, 0x72, 0, 0, 5, 0x5d};
static const uint8_t honda_pdi_id[] = {0x25, 7, 0x8a, 0, 0, 5, 0x45};
static const uint8_t honda_mode2[] = {0x23, 3, 0xda};
static const uint8_t honda_pid1c[] = {0x68, 0x6a, 0xf1, 1, 0x1c, 0xe0};
static const uint8_t honda_pid13[] = {0x68, 0x6a, 0xf1, 1, 0x13, 0xd7};
