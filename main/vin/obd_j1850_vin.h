/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "obd_vin_records.h"

enum { OBD_J1850_MAX_SOURCES = 8 };

/* A functional query can receive interleaved records from several ECUs. */
typedef struct {
    struct {
        uint8_t address;
        obd_vin_records_t vin;
    } sources[OBD_J1850_MAX_SOURCES];
    unsigned count;
} obd_j1850_vin_t;

/* The reader checks timing and CRC before passing the complete frame. */
vin_status_t obd_j1850_vin_feed(obd_j1850_vin_t *s, bool pwm,
                                const uint8_t *frame, size_t length);
vin_status_t obd_j1850_vin_finish(const obd_j1850_vin_t *s, vin_result_t *out);
