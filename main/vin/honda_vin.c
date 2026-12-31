/* SPDX-License-Identifier: GPL-3.0-only */
#include "honda_vin.h"

#include <string.h>
#include "honda_vin_packets.h"

typedef struct {
    const honda_vin_io_t *io;
    honda_profile_t profile;
    unsigned slot;
} reader_t;

vin_status_t honda_vin_decode(const uint8_t *reply, size_t length,
                              vin_result_t *out, bool *pending) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !pending)
        return VIN_INVALID;
    *pending = false;
    if (!reply || length < 5 || length > HONDA_PACKET_MAX || reply[0] != 5 ||
        !honda_checksum_ok(reply, length))
        return VIN_INVALID;
    /* 16FAD: offset 3 is status. Offset 2 is not an E2 echo. */
    if (reply[3] == 0xff) {
        *pending = true;
        return VIN_UNAVAILABLE;
    }
    if (reply[3] == 1)
        return VIN_MISSING;
    if (reply[3])
        return VIN_UNAVAILABLE;
    if (length < 6 || reply[4] > VIN_FIELD_MAX || length < 6u + reply[4])
        return VIN_INVALID;
    return vin_decode(reply + 5, reply[4], out);
}

static honda_transfer_t read_packet(reader_t *r, const uint8_t *request,
                                    size_t length, uint8_t *reply,
                                    size_t capacity, size_t *received,
                                    unsigned sends) {
    *received = 0;
    if (!r->io->current(r->io->ctx))
        return HONDA_ERROR;
    return r->io->read(r->io->ctx, request, length, reply, capacity, received,
                       sends);
}

static honda_transfer_t identity(reader_t *r, const uint8_t *request,
                                 size_t prefix) {
    uint8_t reply[HONDA_PACKET_MAX];
    size_t length;
    honda_transfer_t status =
        read_packet(r, request, request[1], reply, sizeof(reply), &length, 3);
    if (status != HONDA_REPLY)
        return status;
    /* HUTILS projects up to five ID bytes, excluding the checksum. */
    return length > prefix + 1 ? HONDA_REPLY : HONDA_MISS;
}

static honda_transfer_t identify(reader_t *r) {
    honda_transfer_t status = r->io->start(r->io->ctx, HONDA_WAKE_FI);
    r->slot = HONDA_WAKE_FI;
    if (status == HONDA_REPLY) {
        status = identity(r, honda_fi_id, 2);
        if (status == HONDA_REPLY) {
            r->profile = HONDA_FI;
            return status;
        }
        if (status != HONDA_MISS)
            return status;
        status = identity(r, honda_die_id, 2);
        if (status == HONDA_REPLY) {
            r->profile = HONDA_DIE;
            return status;
        }
        if (status != HONDA_MISS)
            return status;
        r->profile = HONDA_PFI;
        return identity(r, honda_pfi_id, 5);
    }
    if (status != HONDA_MISS)
        return status;
    r->slot = HONDA_WAKE_PDI;
    status = r->io->start(r->io->ctx, r->slot);
    if (status == HONDA_REPLY) {
        r->profile = HONDA_PDI;
        return identity(r, honda_pdi_id, 5);
    }
    if (status != HONDA_MISS)
        return status;
    r->profile = HONDA_PFI;
    for (r->slot = HONDA_WAKE_PFI_FIRST; r->slot < HONDA_WAKE_COUNT;
         ++r->slot) {
        status = r->io->start(r->io->ctx, r->slot);
        if (status == HONDA_MISS)
            continue;
        if (status != HONDA_REPLY)
            return status;
        /* B1CC advances property 4 while retaining the started channel. */
        for (; r->slot < HONDA_WAKE_COUNT; ++r->slot) {
            status = identity(r, honda_pfi_id, 5);
            if (status != HONDA_MISS)
                return status;
        }
        return HONDA_MISS;
    }
    return HONDA_MISS;
}

static bool metadata(reader_t *r, const uint8_t *request, size_t scalar_size,
                     uint8_t *value) {
    uint8_t reply[HONDA_PACKET_MAX];
    size_t length;
    honda_transfer_t status =
        read_packet(r, request, request[1], reply, sizeof(reply), &length, 3);
    if (status == HONDA_ERROR)
        return false;
    if (value)
        *value = status == HONDA_REPLY && length >= scalar_size
                     ? reply[scalar_size - 2]
                     : 0;
    return true;
}

static bool prepare(reader_t *r) {
    const honda_vin_io_t *io = r->io;
    if (!io->select(io->ctx, r->profile, r->slot))
        return false;
    if (r->profile == HONDA_DIE)
        return true;
    if (r->profile == HONDA_FI) {
        static const uint8_t sid[] = {0x20, 5, 0x7e, 1, 0x5c};
        static const uint8_t range[] = {0x20, 5, 0xf0, 1, 0xea};
        static const uint8_t ee[] = {0x20, 5, 0x7f, 1, 0x5b};
        uint8_t flags;
        if (!metadata(r, sid, 4, &flags) ||
            ((flags & 1) && !metadata(r, range, 4, NULL)) ||
            !metadata(r, ee, 4, NULL))
            return false;
    } else {
        static const uint8_t pfi_ee[] = {0x25, 7, 0x72, 0, 5, 1, 0x5c};
        static const uint8_t pdi_ee[] = {0x25, 7, 0x8a, 0, 5, 1, 0x44};
        if (!metadata(r, r->profile == HONDA_PDI ? pdi_ee : pfi_ee, 7, NULL))
            return false;
    }
    uint8_t code = r->slot >= HONDA_WAKE_PFI_FIRST || r->profile == HONDA_PDI
                       ? honda_wakes[r->slot][2]
                       : 1;
    uint8_t program[] = {0x7d, 6, code, 1, 0, (uint8_t)(0x7c - code)};
    return metadata(r, program, 0, NULL);
}

static bool restart(reader_t *r) {
    for (unsigned pass = 0; pass < 3; ++pass) {
        honda_transfer_t status = r->io->start(r->io->ctx, r->slot);
        if (status == HONDA_ERROR)
            return false;
        if (status == HONDA_REPLY)
            return true;
    }
    /* The classification caller discards a completed StartComms error. */
    return r->io->current(r->io->ctx);
}

static bool classify(reader_t *r) {
    uint8_t reply[KLINE_MAX_MSG];
    size_t length;
    honda_transfer_t status = read_packet(r, honda_mode2, sizeof(honda_mode2),
                                          reply, sizeof(reply), &length, 3);
    if (status == HONDA_ERROR)
        return false;
    if (status == HONDA_REPLY) {
        if (!r->io->delay(r->io->ctx, 110) ||
            read_packet(r, honda_pid1c, sizeof(honda_pid1c), reply,
                        sizeof(reply), &length, 3) == HONDA_ERROR ||
            read_packet(r, honda_pid13, sizeof(honda_pid13), reply,
                        sizeof(reply), &length, 3) == HONDA_ERROR)
            return false;
        status = read_packet(r, honda_return, sizeof(honda_return), reply,
                             sizeof(reply), &length, 3);
        if (status == HONDA_ERROR)
            return false;
        if (status == HONDA_REPLY) {
            if (!r->io->delay(r->io->ctx, 150))
                return false;
        } else if (!r->io->stop(r->io->ctx, HONDA_STOP_COMMS) || !restart(r)) {
            return false;
        }
    }
    return r->io->stop(r->io->ctx, HONDA_STOP_METHOD5) && restart(r);
}

static vin_status_t acquire(reader_t *r, vin_result_t *candidate) {
    honda_transfer_t status = identify(r);
    if (status == HONDA_MISS)
        return VIN_NO_ENGINE;
    if (status != HONDA_REPLY || !prepare(r) || !classify(r))
        return VIN_IO_ERROR;
    static const uint8_t request[] = {0x25, 4, 0xe2, 0xf5};
    while (r->io->current(r->io->ctx)) {
        uint8_t reply[HONDA_PACKET_MAX];
        size_t length;
        status = read_packet(r, request, sizeof(request), reply, sizeof(reply),
                             &length, 3);
        if (status == HONDA_MISS)
            return VIN_UNAVAILABLE;
        if (status != HONDA_REPLY)
            return VIN_IO_ERROR;
        bool pending;
        vin_status_t decoded =
            honda_vin_decode(reply, length, candidate, &pending);
        if (!pending)
            return decoded;
    }
    return VIN_CANCELLED;
}

vin_status_t honda_vin_read(const honda_vin_io_t *io, vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!io || !io->finish)
        return VIN_INVALID;
    vin_result_t candidate = {0};
    reader_t reader = {.io = io};
    bool valid = out && io->current && io->start && io->read && io->select &&
                 io->stop && io->delay;
    if (!valid) {
        io->finish(io->ctx);
        return VIN_INVALID;
    }
    vin_status_t status = acquire(&reader, &candidate);
    bool current = io->current(io->ctx);
    if (!io->finish(io->ctx))
        return current ? VIN_IO_ERROR : VIN_CANCELLED;
    if (!current || !io->current(io->ctx))
        return VIN_CANCELLED;
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
