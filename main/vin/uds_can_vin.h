/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include "vin.h"

enum { UDS_CAN_VIN_MAX = 27 };

/* Qualify the application layout before sending FC. prefix contains at
 * least four bytes; length is the advertised complete PDU length. */
bool uds_can_vin_shape(const uint8_t prefix[4], size_t length);
vin_status_t uds_can_vin_decode(const uint8_t *pdu, size_t length,
                                vin_result_t *out);
