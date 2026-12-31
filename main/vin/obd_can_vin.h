/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "vin.h"

enum { OBD_CAN_VIN_SIZE = 3 + VIN_LENGTH };

/* Complete Mode 09 PID 02 application PDU; ISO-TP padding is not data. */
vin_status_t obd_can_vin_decode(const uint8_t *pdu, size_t length,
                                vin_result_t *out);
