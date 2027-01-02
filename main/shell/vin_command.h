/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "board_features.h"

#if OPENDIAG_HAS_KLINE
#define VIN_COMMAND_USAGE "vin [show|inventory]"
#else
#define VIN_COMMAND_USAGE "vin inventory"
#endif

void vin_command(int argc, char **argv);
