/* SPDX-License-Identifier: GPL-3.0-only */
#include "honda_can_vin.h"

#include <stdbool.h>
#include <string.h>

typedef struct {
    uint16_t did;
    uint8_t address, offset, width;
    bool fuel_cell;
} engine_t;

/* VEHICLE.APP AAF0: type priority is independent of response order.
 * CANFI has three possible addresses; its last successful tag wins. */
static const engine_t engines[] = {
    {0x2600, 0, 0, 5, false},    /* CANFI */
    {0x2500, 0x10, 0, 5, false}, /* CANDIE */
    {0x2800, 0x07, 4, 5, false}, /* MGECU */
    {0x3100, 0xd2, 0, 5, true},  /* FC-ISU */
    {0x2801, 0x07, 4, 10, true}, /* FC-MG */
};

vin_status_t honda_can_vin_decode(const uint8_t *field, size_t length,
                                  vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !field || !length || length > VIN_FIELD_MAX)
        return VIN_INVALID;
    /* 16F25: 00 and FF are empty. The provider projects at most 21 bytes
     * including count; complete unused suffix bytes do not form the VIN. */
    unsigned count = field[0];
    if (!count || count == 0xff)
        return VIN_MISSING;
    if (count > VIN_FIELD_MAX - 1 || count > length - 1)
        return VIN_INVALID;
    return vin_decode(field + 1, count, out);
}

static bool matches(const engine_t *engine, uint8_t address) {
    return engine->address
               ? engine->address == address
               : address == 0x0e || address == 0x10 || address == 0x11;
}

static vin_status_t identify(const honda_can_vin_io_t *io, uint8_t address,
                             uint16_t did, size_t offset, size_t width) {
    uint8_t data[14];
    if (offset >= sizeof(data) || width > sizeof(data) - offset)
        return VIN_INVALID;
    size_t length = 0;
    vin_status_t status =
        io->read(io->ctx, address, did, data, offset + width, &length);
    if (length > offset + width)
        return VIN_INVALID;
    /* A936 projects a short ID into an initialized result. One copied byte
     * past the selected offset suffices; a header alone is unavailable. */
    return status == VIN_OK && length <= offset ? VIN_UNAVAILABLE : status;
}

static vin_status_t check_kline(const honda_can_vin_io_t *io, uint8_t address,
                                bool *fuel_cell, bool *gateway) {
    static const struct {
        uint8_t address, clear_prefix;
        uint16_t did[6];
    } rules[] = {
        {0x01, 5, {0x2003, 0x2002, 0x2004, 0x2005, 0x2000, 0x2801}},
        {0x02, 5, {0x2104, 0x2102, 0x2107, 0x2100, 0x2109, 0x2801}},
        {0x06, 2, {0x2103, 0x2108, 0x2801}},
        {0x15, 0, {0x2801}},
        {0x5e, 0, {0x8100}},
        {0xd1, 0, {0x3200}},
        {0xd2, 0, {0x2801}},
        {0xef, 0, {0xc000}},
    };
    for (size_t i = 0; i < sizeof(rules) / sizeof(rules[0]); ++i) {
        if (rules[i].address != address)
            continue;
        for (size_t j = 0; j < 6 && rules[i].did[j]; ++j) {
            uint16_t did = rules[i].did[j];
            bool shared = did == 0x2801 && (address == 1 || address == 2);
            uint8_t data[12] = {0};
            size_t length = 0;
            vin_status_t status =
                io->read(io->ctx, address, did, data, shared ? 12 : 4, &length);
            if (length > (shared ? 12u : 4u))
                return VIN_INVALID;
            if (status == VIN_UNAVAILABLE ||
                (status == VIN_OK && length <= (shared ? 11u : 0u)))
                continue;
            if (status != VIN_OK)
                return status;
            /* First hit classifies this occurrence. AIMA2 shares 2801
             * with fuel-cell systems; byte 11 equal to 4 clears this gate. */
            if (j < rules[i].clear_prefix || (shared && data[11] == 4))
                break;
            if (address == 0xef)
                *gateway = true;
            else
                *fuel_cell = true;
            break;
        }
        break;
    }
    return VIN_OK;
}

vin_status_t honda_can_vin_read(const honda_can_vin_io_t *io,
                                vin_result_t *out) {
    if (out)
        memset(out, 0, sizeof(*out));
    if (!out || !io || !io->inventory || !io->read || !io->classify)
        return VIN_INVALID;
    uint8_t addresses[49], tags[sizeof(engines) / sizeof(engines[0])] = {0};
    size_t count = 0;
    vin_status_t status =
        io->inventory(io->ctx, addresses, sizeof(addresses), &count);
    if (status != VIN_OK)
        return status;
    if (count > sizeof(addresses))
        return VIN_INVALID;
    bool fuel_cell = false, gateway = false;
    for (size_t i = 0; i < count; ++i) {
        bool tagged = false;
        for (size_t j = 0; j < sizeof(tags); ++j) {
            const engine_t *engine = &engines[j];
            if (!matches(engine, addresses[i]))
                continue;
            status = identify(io, addresses[i], engine->did, 0, 4);
            if (status == VIN_UNAVAILABLE)
                continue;
            if (status != VIN_OK)
                return status;
            tags[j] = addresses[i];
            fuel_cell |= engine->fuel_cell;
            tagged = true;
            break;
        }
        if (!tagged) {
            status = check_kline(io, addresses[i], &fuel_cell, &gateway);
            if (status != VIN_OK)
                return status;
        }
    }
    for (size_t i = 0; i < sizeof(tags); ++i) {
        if (!tags[i])
            continue;
        const engine_t *engine = &engines[i];
        status =
            identify(io, tags[i], engine->did, engine->offset, engine->width);
        /* A selected miss never substitutes another tagged engine. */
        if (status == VIN_UNAVAILABLE)
            break;
        if (status != VIN_OK)
            return status;
        status = io->classify(io->ctx, tags[i]);
        if (status != VIN_OK)
            return status;
        uint8_t field[VIN_FIELD_MAX];
        size_t length = 0;
        status =
            io->read(io->ctx, tags[i], 0xf190, field, sizeof(field), &length);
        return status == VIN_OK ? honda_can_vin_decode(field, length, out)
                                : status;
    }
    /* VEHICLE.APP checks fuel-cell tags at B8E5 before CANGW at B8FB,
     * only after engine identification misses, regardless of reply order. */
    if (fuel_cell)
        return VIN_UNRESOLVED;
    return gateway ? VIN_GATEWAY : VIN_NO_ENGINE;
}
