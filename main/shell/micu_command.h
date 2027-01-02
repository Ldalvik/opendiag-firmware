/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#define MICU_USAGE                                                             \
    "micu discover classic [YEAR MODEL] [skip-13] [skip-14] [skip-72] | micu " \
    "discover counted [43|44|45]"
void micu_command(int argc, char **argv);
