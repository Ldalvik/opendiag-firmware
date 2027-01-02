/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { MICU_CLASSIC = 1, MICU_COUNTED } micu_family_t;
typedef enum {
    MICU_OK,
    MICU_INVALID,
    MICU_OPEN_FAILED,
    MICU_IO_ERROR,
    MICU_BAD_FRAME,
    MICU_REJECTED,
    MICU_NO_GATEWAY,
    MICU_BAD_IDENTITY,
    MICU_BAD_ROSTER,
    MICU_CLOSE_FAILED,
    MICU_CANCELLED,
} micu_status_t;

/* Classic CreateEcuId uses an HDS model key and a model year. Leave both
 * unset if only the role exclusions are known. */
typedef struct {
    uint16_t year;
    const char *model;
    bool driver_removed;
    bool assistant_removed;
    bool alt_removed;
} micu_classic_profile_t;

typedef struct {
    uint8_t address;
    uint8_t id[6];
    uint8_t observed_len; /* Bytes received before any classic zero-fill. */
    bool blank : 1;       /* All-zero or all-FF primary observation. */
    bool configured : 1;  /* Classic fallback, never a wire observation. */
    bool has_config : 1;  /* Fallback resolved from supplied vehicle data. */
    bool has_vid : 1;
    bool vid_service_failed : 1; /* No final result to match against an EV. */
    uint8_t vid[6]; /* Counted variant read, independent of the primary ID. */
} micu_identity_t;

/* Resolve on demand after close. One result is enough for the console,
 * even when all 46 controllers are present. */
typedef enum {
    MICU_PROFILE_REQUIRED,
    MICU_CLASSIC_UNMAPPED,
    MICU_CLASSIC_CANDIDATE,
    MICU_PRIMARY_ONLY,
    MICU_VID_EXCEPTION,
    MICU_NO_VARIANT,
    MICU_VARIANT_SELECTED,
} micu_match_t;

typedef struct {
    uint8_t key[7]; /* Classic CreateEcuId including the U.S. suffix. */
    uint16_t row;
    char name[28]; /* Classic candidate alias or counted EV short name. */
    uint16_t code, vendor;
} micu_lookup_t;

micu_match_t micu_lookup(micu_family_t family, const micu_identity_t *id,
                         micu_lookup_t *out);

typedef struct {
    micu_family_t family;
    uint8_t gateway;
    bool slow;
    bool roster_complete;
    bool identity_conflict;
    bool driver_removed; /* A removed classic link can still appear on page 02.
                          */
    uint8_t tags[36];
    size_t tag_count;
    micu_identity_t identities[46]; /* Gateway first, then up to 45 children. */
    size_t identity_count;
} micu_result_t;

typedef struct {
    uint8_t bytes[32];
    size_t len;
    /* Both offsets use the same confirmed TX end, even after pending. */
    uint32_t elapsed_us;       /* Timestamp of the received frame. */
    uint32_t previous_poll_us; /* Counted scheduler pass before this one. */
} micu_frame_t;

/* Only a provider that observes a completed API call can report an empty
 * handle, a reset request (classic open status 3), or a retryable failure.
 * Raw UART errors, silence and uncertain writes are always errors. */
typedef enum {
    MICU_OPEN_ERROR,
    MICU_OPENED,
    MICU_OPEN_EMPTY,
    MICU_OPEN_RESET,
} micu_open_t;
typedef enum {
    MICU_TX_ERROR, /* Transmission may have started. */
    MICU_SENT,
    MICU_PROVIDER_FAILED,
    MICU_NOT_SENT, /* Refused before submission. */
} micu_tx_t;
typedef enum {
    MICU_RX_ERROR,
    MICU_RX_FRAME,
    MICU_RX_SETTLED_EMPTY,
    MICU_RX_WINDOW_END, /* Full window or operator stop, guarded by a
                         * final worker settle on the original claim. */
    MICU_RX_CANCELLED,
    MICU_RX_SERVICE_FAILED, /* Completed counted service error or empty finish.
                             */
} micu_rx_t;

/* A completed classic mode-2 IOCTL. The returned bytes remain owned by
 * the provider until the next call. A failed call may have no buffer. */
typedef struct {
    int32_t api;
    bool mode_flag;
    const uint8_t *data;
    size_t len;
} micu_ioctl_result_t;

typedef struct {
    uint8_t raw;
    uint8_t status;
    bool default_success;
} micu_wake_status_t;

bool micu_classic_wake_status(bool slow, const micu_ioctl_result_t *reply,
                              micu_wake_status_t *out);

/* Select receive semantics at the protocol layer. Only discovery reads
 * use the counted scheduler or the classic empty-read retry. */
typedef enum {
    MICU_WINDOW_WIRE,
    MICU_WINDOW_DISCOVERY,
    MICU_WINDOW_ACTIVATION,
} micu_window_t;

/* One synchronous invocation. All frames include their checksum. The transport
 * must reject lost ownership, cancellation, stale RX, and uncertain writes.
 * SETTLED_EMPTY requires a complete clean window and a guarded worker settle.
 * A queue timeout alone is RX_ERROR. */
typedef struct {
    void *ctx;
    micu_open_t (*open)(void *ctx, micu_family_t family);
    micu_status_t (*close)(void *ctx);
    micu_tx_t (*send)(void *ctx, bool fast, const uint8_t *bytes, size_t len);
    micu_rx_t (*receive)(void *ctx, micu_window_t window, uint32_t deadline_us,
                         micu_frame_t *frame);
    /* Success certifies sync, both keys, inverse KB2 echo and inverse address.
     */
    micu_tx_t (*five_baud)(void *ctx, uint8_t address, uint8_t keys[2]);
    bool (*reset)(void *ctx); /* Only for a classic provider with OPEN_RESET. */
    /* Optional full classic IOCTL 5 or 4 in place of split raw wake I/O.
     * False means the call did not complete and cannot earn a retry. */
    bool (*classic_ioctl)(void *ctx, unsigned op, const uint8_t *input,
                          size_t len, micu_ioctl_result_t *reply);
} micu_io_t;

/* Fresh diagnostic discovery only. Results become visible after a clean close.
 */
micu_status_t micu_discover(micu_family_t family, uint8_t link_count,
                            const micu_io_t *io, micu_result_t *out);
micu_status_t micu_discover_classic(const micu_classic_profile_t *profile,
                                    const micu_io_t *io, micu_result_t *out);
const char *micu_status_name(micu_status_t status);
