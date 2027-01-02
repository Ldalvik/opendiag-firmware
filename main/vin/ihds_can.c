/* SPDX-License-Identifier: GPL-3.0-only */
#include "ihds_can.h"

#include <string.h>
#include "vin_can_bus.h"

enum { P2_US = 150000, P2_STAR_US = 5050000, PENDING_US = 20000000 };

static vin_status_t receive(vin_can_bus_t *bus, struct can_frame *frame,
                            int64_t until) {
    for (;;) {
        bus_msg_t msg;
        bus_msg_init(&msg, frame->data, sizeof(frame->data));
        int n = 0;
        vin_status_t status = vin_can_receive_until(bus, &msg, until, &n);
        if (status != VIN_OK)
            return status;
        status = vin_can_stamp(bus, msg.timestamp_us);
        if (status != VIN_OK)
            return status;
        if (!vin_can_diagnostic(msg.id))
            continue;
        if ((int32_t)(bus->rx_us - bus->tx_us) <= 0 ||
            vin_can_at(bus->rx_us) >= until ||
            (msg.id & ~0xffu) != (CAN_EFF_FLAG | 0x18daf100u))
            return VIN_CONFLICT;
        if (n != 8 || msg.len != 8)
            return VIN_INVALID;
        frame->id = msg.id;
        frame->dlc = 8;
        return VIN_OK;
    }
}

/* P2FULL member 3760 selects physical links after collection. EF matters
 * only once the eligible engine links have been exhausted. */
static vin_status_t collect(vin_can_bus_t *bus, ihds_inventory_t *out) {
    static const uint8_t priority[] = {0x0e, 0x10, 0x11, 0x07};
    _Static_assert(sizeof(priority) == sizeof(out->readers),
                   "Selector reader capacity");
    const struct can_frame request = {
        .id = CAN_EFF_FLAG | 0x18dbeff1u,
        .dlc = 8,
        .data = {2, 0x3e, 0, 0x55, 0x55, 0x55, 0x55, 0x55}};
    vin_status_t status = vin_can_send(bus, &request, true);
    if (status != VIN_OK)
        return status;

    enum { PENDING = 1, PRESENT };
    uint8_t state[256] = {0};
    int64_t sent = vin_can_at(bus->tx_us);
    int64_t until = sent + P2_US;
    int64_t pending_end = 0;
    for (;;) {
        /* Bound continuous duplicates. The first NRC 78 starts a separate
         * completion limit that later replies cannot move. */
        if (!pending_end && until > sent + PENDING_US)
            return VIN_IO_ERROR;
        if (pending_end && until > pending_end)
            until = pending_end;
        struct can_frame reply;
        status = receive(bus, &reply, until);
        if (status == VIN_ABSENT)
            break;
        if (status != VIN_OK)
            return status;

        /* P2/P2* belongs to the functional link. Only the pending state
         * belongs to a particular responder, including unknown addresses. */
        int64_t received = vin_can_at(bus->rx_us);
        uint8_t src = (uint8_t)reply.id;
        bool negative = !memcmp(reply.data, "\x03\x7f\x3e", 3) && reply.data[3];
        if (negative && reply.data[3] == 0x78) {
            if (!pending_end)
                pending_end = received + PENDING_US;
            state[src] = PENDING;
            until = received + P2_STAR_US;
            continue;
        }
        /* Selector takes the underlying physical address even on a
         * terminal negative. Repeats reload P2 but occupy just one slot. */
        if (!negative && memcmp(reply.data, "\x02\x7e\x00", 3))
            return VIN_INVALID;
        state[src] = PRESENT;
        until = received + P2_US;
    }
    /* A stranded responder blocks the whole result, even after an
     * earlier terminal reply from that same address. */
    if (memchr(state, PENDING, sizeof(state)))
        return VIN_IO_ERROR;
    if (!memchr(state, PRESENT, sizeof(state)))
        return VIN_ABSENT;
    for (size_t i = 0; i < sizeof(priority); ++i)
        if (state[priority[i]] == PRESENT)
            out->readers[out->count++] = priority[i];
    out->gateway = state[0xef] == PRESENT;
    if (out->count)
        return VIN_OK;
    return out->gateway ? VIN_GATEWAY : VIN_UNRESOLVED;
}

vin_status_t ihds_can_inventory(const vin_owner_t *owner,
                                ihds_inventory_t *out) {
    if (!out)
        return VIN_INVALID;
    *out = (ihds_inventory_t){0};
    vin_can_observation_t seen;
    vin_status_t status = vin_can_observe(owner, false, &seen);
    if (status != VIN_OK)
        return status;
    vin_can_bus_t bus;
    status = vin_can_init(&bus, &seen.owner, seen.deadline);
    if (status != VIN_OK)
        return status;
    status = vin_can_open(&bus, seen.bitrate, false);
    if (status != VIN_OK)
        return status;
    ihds_inventory_t candidate = {0};
    status = collect(&bus, &candidate);
    status = vin_can_close(&bus, status);
    if (status == VIN_OK)
        *out = candidate;
    return status;
}
