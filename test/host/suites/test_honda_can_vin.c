/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "honda_can_vin.h"
#include "td_test.h"

typedef struct {
    uint8_t address;
    uint16_t did;
    size_t capacity, length;
    uint8_t data[21];
    vin_status_t status;
} step_t;
static uint8_t addresses[49];
static size_t address_count, count, next;
static step_t steps[96];
static unsigned classifications;
static uint8_t selected;
static vin_status_t inventory_status, classification_status;

void td_setup(void) {
    memset(addresses, 0, sizeof(addresses));
    memset(steps, 0, sizeof(steps));
    count = next = address_count = classifications = selected = 0;
    inventory_status = classification_status = VIN_OK;
}

static vin_status_t inventory(void *ctx, uint8_t *out, size_t capacity,
                              size_t *n) {
    TEST_ASSERT_EQUAL_INT(49, capacity);
    memcpy(out, addresses, address_count);
    *n = address_count;
    return inventory_status;
}
static vin_status_t read_did(void *ctx, uint8_t address, uint16_t did,
                             uint8_t *data, size_t capacity, size_t *length) {
    TEST_ASSERT(next < count);
    const step_t *step = &steps[next++];
    TEST_ASSERT_EQUAL_INT(step->address, address);
    TEST_ASSERT_EQUAL_INT(step->did, did);
    TEST_ASSERT_EQUAL_INT(step->capacity, capacity);
    memset(data, 0, capacity);
    size_t copied = step->length < capacity ? step->length : capacity;
    memcpy(data, step->data, copied);
    *length = step->length;
    return step->status;
}
static vin_status_t classify(void *ctx, uint8_t address) {
    ++classifications;
    selected = address;
    return classification_status;
}
static const honda_can_vin_io_t io = {
    .inventory = inventory, .read = read_did, .classify = classify};

static step_t *read_step(uint8_t address, uint16_t did, size_t capacity,
                         size_t length, vin_status_t status) {
    TEST_ASSERT(count < sizeof(steps) / sizeof(steps[0]));
    step_t *step = &steps[count++];
    *step = (step_t){.address = address,
                     .did = did,
                     .capacity = capacity,
                     .length = length,
                     .status = status};
    return step;
}
static void tag(uint8_t address, uint16_t did) {
    read_step(address, did, 4, 1, VIN_OK);
}
static void miss(uint8_t address, uint16_t did) {
    read_step(address, did, 4, 0, VIN_UNAVAILABLE);
}
static void vin(uint8_t address) {
    step_t *step = read_step(address, 0xf190, 21, 18, VIN_OK);
    step->data[0] = 17;
    memcpy(step->data + 1, "1HGEJ6622TA000001", 17);
}
static void run(vin_status_t expected) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, honda_can_vin_read(&io, &out));
    TEST_ASSERT_EQUAL_INT(count, next);
    if (expected == VIN_OK)
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(last_successful_gasoline_tag_wins_including_duplicate_occurrences) {
    for (unsigned later_miss = 0; later_miss < 2; ++later_miss) {
        td_setup();
        memcpy(addresses, "\x0e\x10\x0e", 3);
        address_count = 3;
        tag(14, 0x2600);
        tag(16, 0x2600);
        if (later_miss)
            miss(14, 0x2600);
        else
            tag(14, 0x2600);
        uint8_t winner = later_miss ? 16 : 14;
        read_step(winner, 0x2600, 5, 1, VIN_OK);
        vin(winner);
        run(VIN_OK);
        TEST_ASSERT_EQUAL_INT(winner, selected);
        TEST_ASSERT_EQUAL_INT(1, classifications);
    }
}

TEST(type_priority_overrides_arrival_order_and_id_widths_are_classic) {
    static const struct {
        uint8_t address, offset, width;
        uint16_t did;
    } cases[] = {{14, 0, 5, 0x2600},
                 {16, 0, 5, 0x2500},
                 {7, 4, 5, 0x2800},
                 {0xd2, 0, 5, 0x3100},
                 {7, 4, 10, 0x2801}};
    for (unsigned family = 0; family < 5; ++family) {
        td_setup();
        addresses[0] = cases[family].address;
        address_count = 1;
        if (family == 1)
            miss(16, 0x2600);
        if (family == 4)
            miss(7, 0x2800);
        tag(cases[family].address, cases[family].did);
        read_step(cases[family].address, cases[family].did,
                  cases[family].offset + cases[family].width,
                  cases[family].offset + 1, VIN_OK);
        vin(cases[family].address);
        run(VIN_OK);
    }
    td_setup();
    memcpy(addresses, "\x07\xd2\x10\x0e", 4);
    address_count = 4;
    tag(7, 0x2800);
    tag(0xd2, 0x3100);
    miss(16, 0x2600);
    tag(16, 0x2500);
    tag(14, 0x2600);
    read_step(14, 0x2600, 5, 5, VIN_OK);
    vin(14);
    run(VIN_OK);
    TEST_ASSERT_EQUAL_INT(14, selected);
}

TEST(selected_identity_miss_never_selects_a_lower_priority_engine) {
    for (unsigned fuel_cell = 0; fuel_cell < 2; ++fuel_cell) {
        td_setup();
        addresses[0] = 14;
        addresses[1] = fuel_cell ? 0xd2 : 7;
        address_count = 2;
        tag(14, 0x2600);
        tag(addresses[1], fuel_cell ? 0x3100 : 0x2800);
        read_step(14, 0x2600, 5, 0, VIN_UNAVAILABLE);
        run(fuel_cell ? VIN_UNRESOLVED : VIN_NO_ENGINE);
        TEST_ASSERT_EQUAL_INT(0, classifications);
    }
}

TEST(a_selected_id_needs_one_byte_past_its_own_offset) {
    addresses[0] = 7;
    address_count = 1;
    tag(7, 0x2800);
    read_step(7, 0x2800, 9, 4, VIN_OK);
    run(VIN_NO_ENGINE);
}

TEST(failed_identity_and_classification_never_request_a_vin) {
    for (unsigned fault = 0; fault < 2; ++fault) {
        td_setup();
        addresses[0] = 14;
        address_count = 1;
        if (!fault)
            read_step(14, 0x2600, 4, 0, VIN_IO_ERROR);
        else {
            tag(14, 0x2600);
            read_step(14, 0x2600, 5, 5, VIN_OK);
            classification_status = VIN_CANCELLED;
        }
        run(fault ? VIN_CANCELLED : VIN_IO_ERROR);
    }
}

TEST(a_gateway_cannot_override_a_missing_unavailable_or_invalid_f190) {
    const vin_status_t statuses[] = {VIN_MISSING, VIN_MISSING, VIN_UNAVAILABLE,
                                     VIN_INVALID};
    for (unsigned i = 0; i < 4; ++i) {
        td_setup();
        addresses[0] = 14;
        addresses[1] = 0xef;
        address_count = 2;
        tag(14, 0x2600);
        tag(0xef, 0xc000);
        read_step(14, 0x2600, 5, 5, VIN_OK);
        step_t *step = read_step(14, 0xf190, 21, 1, VIN_OK);
        step->data[0] = i == 0 ? 0 : i == 1 ? 255 : 17;
        if (i == 2)
            step->status = VIN_UNAVAILABLE;
        run(statuses[i]);
    }
}

TEST(each_non_engine_blocker_stops_kline_after_its_first_identity_hit) {
    const uint8_t sources[] = {1, 2, 6, 0x15, 0x5e, 0xd1, 0xd2, 0xef};
    const uint16_t dids[][6] = {
        {0x2003, 0x2002, 0x2004, 0x2005, 0x2000, 0x2801},
        {0x2104, 0x2102, 0x2107, 0x2100, 0x2109, 0x2801},
        {0x2103, 0x2108, 0x2801},
        {0x2801},
        {0x8100},
        {0x3200},
        {0x2801},
        {0xc000}};
    for (unsigned i = 0; i < sizeof(sources); ++i) {
        td_setup();
        uint8_t address = sources[i];
        addresses[0] = address;
        address_count = 1;
        if (address == 0xd2)
            miss(address, 0x3100);
        unsigned j = 0;
        while (j + 1 < 6 && dids[i][j + 1]) {
            miss(address, dids[i][j]);
            ++j;
        }
        read_step(address, dids[i][j], i < 2 ? 12 : 4, i < 2 ? 12 : 1, VIN_OK);
        run(address == 0xef ? VIN_GATEWAY : VIN_UNRESOLVED);
    }
}

TEST(fuel_cell_evidence_precedes_a_gateway_in_either_reply_order) {
    for (unsigned first = 0; first < 2; ++first) {
        td_setup();
        addresses[first] = 0xef;
        addresses[1 - first] = 0x15;
        address_count = 2;
        for (unsigned i = 0; i < address_count; ++i)
            tag(addresses[i], addresses[i] == 0xef ? 0xc000 : 0x2801);
        run(VIN_UNRESOLVED);
        TEST_ASSERT_EQUAL_INT(0, classifications);
    }
}

TEST(gateway_only_applies_after_the_selected_engine_id_misses) {
    for (unsigned found = 0; found < 2; ++found) {
        td_setup();
        addresses[0] = 0xef;
        addresses[1] = 14;
        address_count = 2;
        tag(0xef, 0xc000);
        tag(14, 0x2600);
        read_step(14, 0x2600, 5, found, found ? VIN_OK : VIN_UNAVAILABLE);
        if (found)
            vin(14);
        run(found ? VIN_OK : VIN_GATEWAY);
        TEST_ASSERT_EQUAL_INT(found, classifications);
    }
}

TEST(a_fuel_cell_engine_tag_survives_a_selected_id_miss_with_a_gateway) {
    addresses[0] = 0xd2;
    addresses[1] = 0xef;
    address_count = 2;
    tag(0xd2, 0x3100);
    tag(0xef, 0xc000);
    read_step(0xd2, 0x3100, 5, 0, VIN_UNAVAILABLE);
    run(VIN_UNRESOLVED);
    TEST_ASSERT_EQUAL_INT(0, classifications);
}

TEST(aima2_discriminator_and_earlier_clear_hits_do_not_block_kline) {
    for (unsigned source = 1; source <= 2; ++source) {
        for (unsigned early = 0; early < 2; ++early) {
            td_setup();
            addresses[0] = (uint8_t)source;
            address_count = 1;
            const uint16_t dids[2][5] = {
                {0x2003, 0x2002, 0x2004, 0x2005, 0x2000},
                {0x2104, 0x2102, 0x2107, 0x2100, 0x2109}};
            if (early)
                tag(source, dids[source - 1][0]);
            else {
                for (unsigned j = 0; j < 5; ++j)
                    miss(source, dids[source - 1][j]);
                read_step(source, 0x2801, 12, 12, VIN_OK)->data[11] = 4;
            }
            run(VIN_NO_ENGINE);
        }
    }
}

TEST(unrecognized_addresses_and_clean_empty_inventories_are_engine_misses) {
    addresses[0] = 0xee;
    address_count = 1;
    run(VIN_NO_ENGINE);
    td_setup();
    inventory_status = VIN_NO_ENGINE;
    run(VIN_NO_ENGINE);
    td_setup();
    inventory_status = VIN_CONFLICT;
    run(VIN_CONFLICT);
}

TEST(a_new_read_does_not_inherit_an_engine_tag_or_blocker) {
    addresses[0] = addresses[1] = 0xef;
    address_count = 2;
    tag(0xef, 0xc000);
    miss(0xef, 0xc000);
    run(VIN_GATEWAY);
    address_count = 0;
    run(VIN_NO_ENGINE);
}

TEST(a_callback_cannot_claim_more_projected_bytes_than_its_buffer) {
    for (unsigned stage = 0; stage < 3; ++stage) {
        td_setup();
        addresses[0] = stage == 1 ? 0xef : 14;
        address_count = 1;
        if (stage == 0)
            read_step(14, 0x2600, 4, 5, VIN_OK);
        else if (stage == 1)
            read_step(0xef, 0xc000, 4, 5, VIN_OK);
        else {
            tag(14, 0x2600);
            read_step(14, 0x2600, 5, 5, VIN_OK);
            read_step(14, 0xf190, 21, 22, VIN_OK);
        }
        run(VIN_INVALID);
    }
}

TEST(counted_f190_preserves_classic_initial_field_outcomes) {
    uint8_t field[21] = {17};
    memcpy(field + 1, "1HGEJ6622TA000001", 17);
    vin_result_t out;
    for (size_t length = 18; length <= 21; ++length) {
        field[20] = 0xa5;
        TEST_ASSERT_EQUAL_INT(VIN_OK,
                              honda_can_vin_decode(field, length, &out));
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    }
    for (size_t length = 1; length < 18; ++length) {
        TEST_ASSERT_EQUAL_INT(VIN_INVALID,
                              honda_can_vin_decode(field, length, &out));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    field[0] = 0;
    TEST_ASSERT_EQUAL_INT(VIN_MISSING, honda_can_vin_decode(field, 1, &out));
    field[0] = 255;
    TEST_ASSERT_EQUAL_INT(VIN_MISSING, honda_can_vin_decode(field, 1, &out));
    field[0] = 18;
    field[18] = ' ';
    TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION,
                          honda_can_vin_decode(field, 19, &out));
    field[18] = 0;
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, honda_can_vin_decode(field, 19, &out));
    field[0] = 17;
    field[9] = '3';
    TEST_ASSERT_EQUAL_INT(VIN_NEEDS_CORRECTION,
                          honda_can_vin_decode(field, 18, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, honda_can_vin_decode(NULL, 0, &out));
}
