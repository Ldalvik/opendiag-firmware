/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include "micu.h"

enum {
    MICU_CLASSIC_WAKE_ATTEMPTS = 6,
    MICU_ID_LOCAL = 0x14,
    MICU_PAGE_WIDTH = 6,
    MICU_FAST_MS = 650,
    MICU_CLASSIC_READ_MS = 1100,
    MICU_COUNTED_ID_MS = 1500,
    MICU_COUNTED_LOCAL_MS = 2000,
    MICU_SLOW_START_MS = 1500,
    MICU_P2_STAR_US = 5000000,
    MICU_COUNTED_TICK_US = 100,
};

typedef struct {
    const micu_io_t *io;
    const micu_classic_profile_t *classic;
    micu_result_t result;
    uint8_t link_count;
    uint8_t model_code;
    bool opened;
    bool service_failed;
    bool wire_reads; /* Counted manual reads use the physical receive window. */
} micu_session_t;

/* Manual K-Line passes whole milliseconds since TX to the HDS handlers.
 * Keep the transport API in microseconds, including discovery's finer tick. */
static inline uint32_t micu_wire_time(uint32_t us) {
    return us / 1000u * 1000u;
}

/* Start with a zeroed session plus IO, family and optional profile. The
 * inventory belongs to the caller and is valid only after a clean close. */
micu_status_t micu_scan(micu_session_t *s);
micu_status_t micu_open_channel(micu_session_t *s);
micu_status_t micu_close_channel(micu_session_t *s);
micu_status_t micu_wake(micu_session_t *s, bool fast);
const uint8_t *micu_payload(const micu_frame_t *frame, uint8_t address,
                            size_t *size);
bool micu_classic_terminal(uint8_t nrc);
/* The optional destination holds one page. A rejected read leaves both
 * outputs untouched, preserving the caller's zero-filled slots. */
micu_status_t micu_read(micu_session_t *s, uint8_t address, uint8_t local,
                        uint8_t data[MICU_PAGE_WIDTH], uint8_t *len);
bool micu_prepare_classic(micu_session_t *s);
micu_status_t micu_roster(micu_session_t *s);
micu_status_t micu_identity(micu_session_t *s, uint8_t address, uint8_t *slot);
