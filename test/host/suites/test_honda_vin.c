/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "honda_vin.h"
#include "honda_vin_packets.h"
#include "td_test.h"

enum operation { START, READ, SELECT, STOP, DELAY };
typedef struct {
    enum operation operation;
    unsigned value, slot;
    bool raw;
    honda_transfer_t status;
    uint8_t request[11], reply[27];
    size_t length, received;
} step_t;
static step_t steps[64];
static unsigned count, next, finishes;
static bool live, clean_close, lose_on_close;

void td_setup(void) {
    memset(steps, 0, sizeof(steps));
    count = next = finishes = 0;
    live = clean_close = true;
    lose_on_close = false;
}

static step_t *queue(enum operation operation, unsigned value,
                     honda_transfer_t status) {
    TEST_ASSERT(count < 64);
    step_t *step = &steps[count++];
    step->operation = operation;
    step->value = value;
    step->status = status;
    return step;
}
static step_t *take(enum operation operation) {
    TEST_ASSERT(next < count);
    step_t *step = &steps[next++];
    TEST_ASSERT_EQUAL_INT(operation, step->operation);
    return step;
}
static bool current(void *ctx) { return live; }
static honda_transfer_t start(void *ctx, unsigned slot) {
    step_t *step = take(START);
    TEST_ASSERT_EQUAL_INT(step->value, slot);
    return step->status;
}
static bool select_engine(void *ctx, honda_profile_t profile, unsigned slot) {
    step_t *step = take(SELECT);
    TEST_ASSERT_EQUAL_INT(step->value, profile);
    TEST_ASSERT_EQUAL_INT(step->slot, slot);
    return true;
}
static bool stop(void *ctx, honda_stop_t stop) {
    TEST_ASSERT_EQUAL_INT(take(STOP)->value, stop);
    return true;
}
static bool delay(void *ctx, unsigned ms) {
    TEST_ASSERT_EQUAL_INT(take(DELAY)->value, ms);
    return true;
}
static bool finish(void *ctx) {
    ++finishes;
    if (lose_on_close)
        live = false;
    return clean_close;
}
static honda_transfer_t read_packet(void *ctx, const uint8_t *request,
                                    size_t length, uint8_t *reply,
                                    size_t capacity, size_t *received,
                                    unsigned sends) {
    step_t *step = take(READ);
    TEST_ASSERT_EQUAL_INT(step->length, length);
    TEST_ASSERT_EQUAL_MEM(step->request, request, length);
    TEST_ASSERT_EQUAL_INT(3, sends);
    TEST_ASSERT_EQUAL_INT(step->raw ? KLINE_MAX_MSG : HONDA_PACKET_MAX,
                          capacity);
    TEST_ASSERT(step->received <= capacity);
    memcpy(reply, step->reply, step->received);
    *received = step->received;
    return step->status;
}
static const honda_vin_io_t io = {.current = current,
                                  .start = start,
                                  .read = read_packet,
                                  .select = select_engine,
                                  .stop = stop,
                                  .delay = delay,
                                  .finish = finish};

static step_t *packet(const uint8_t *request, size_t length, bool raw,
                      honda_transfer_t status, size_t received) {
    step_t *step = queue(READ, 0, status);
    memcpy(step->request, request, length);
    step->length = length;
    step->raw = raw;
    step->received = received;
    return step;
}
static void e2_reply(step_t *step, uint8_t status) {
    step->received = status ? 5 : 23;
    step->reply[0] = 5;
    step->reply[1] = 0xa5; /* Neither a length nor an E2 echo is required. */
    step->reply[2] = 0x42;
    step->reply[3] = status;
    if (!status) {
        step->reply[4] = 17;
        memcpy(step->reply + 5, "1HGEJ6622TA000001", 17);
    }
    uint8_t sum = 0;
    for (size_t i = 0; i + 1 < step->received; ++i)
        sum += step->reply[i];
    step->reply[step->received - 1] = -sum;
}
static step_t *vin_packet(uint8_t status) {
    static const uint8_t request[] = {0x25, 4, 0xe2, 0xf5};
    step_t *step = packet(request, sizeof(request), false, HONDA_REPLY, 0);
    e2_reply(step, status);
    return step;
}
static void fi_prefix(void) {
    queue(START, 0, HONDA_REPLY);
    packet(honda_fi_id, sizeof(honda_fi_id), false, HONDA_REPLY, 8);
    queue(SELECT, HONDA_FI, HONDA_REPLY);
    static const uint8_t sid[] = {0x20, 5, 0x7e, 1, 0x5c};
    static const uint8_t ee[] = {0x20, 5, 0x7f, 1, 0x5b};
    static const uint8_t program[] = {0x7d, 6, 1, 1, 0, 0x7b};
    packet(sid, sizeof(sid), false, HONDA_REPLY, 4);
    packet(ee, sizeof(ee), false, HONDA_REPLY, 4);
    packet(program, sizeof(program), false, HONDA_REPLY, 4);
}
static void classification(unsigned slot) {
    packet(honda_mode2, sizeof(honda_mode2), true, HONDA_MISS, 0);
    queue(STOP, HONDA_STOP_METHOD5, HONDA_REPLY);
    queue(START, slot, HONDA_REPLY);
}
static void run(vin_status_t expected) {
    vin_result_t out;
    memset(&out, 0xa5, sizeof(out));
    TEST_ASSERT_EQUAL_INT(expected, honda_vin_read(&io, &out));
    TEST_ASSERT_EQUAL_INT(count, next);
    TEST_ASSERT_EQUAL_INT(1, finishes);
    if (expected == VIN_OK)
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    else
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(fi_reads_hds_metadata_and_classification_before_e2) {
    fi_prefix();
    classification(0);
    vin_packet(0);
    run(VIN_OK);
}
TEST(id_misses_use_die_then_pfi_on_the_same_start) {
    queue(START, 0, HONDA_REPLY);
    packet(honda_fi_id, sizeof(honda_fi_id), false, HONDA_MISS, 0);
    packet(honda_die_id, sizeof(honda_die_id), false, HONDA_MISS, 0);
    packet(honda_pfi_id, sizeof(honda_pfi_id), false, HONDA_REPLY, 11);
    queue(SELECT, HONDA_PFI, HONDA_REPLY);
    static const uint8_t ee[] = {0x25, 7, 0x72, 0, 5, 1, 0x5c};
    static const uint8_t program[] = {0x7d, 6, 1, 1, 0, 0x7b};
    packet(ee, sizeof(ee), false, HONDA_REPLY, 7);
    packet(program, sizeof(program), false, HONDA_REPLY, 4);
    classification(0);
    vin_packet(0);
    run(VIN_OK);
}
TEST(diesel_is_selected_before_classification_without_petrol_metadata) {
    queue(START, 0, HONDA_REPLY);
    packet(honda_fi_id, sizeof(honda_fi_id), false, HONDA_MISS, 0);
    packet(honda_die_id, sizeof(honda_die_id), false, HONDA_REPLY, 8);
    queue(SELECT, HONDA_DIE, HONDA_REPLY);
    classification(0);
    vin_packet(0);
    run(VIN_OK);
}
TEST(pfi_variants_follow_only_two_completed_start_misses) {
    for (unsigned i = 0; i < HONDA_WAKE_COUNT; ++i)
        queue(START, i, HONDA_MISS);
    run(VIN_NO_ENGINE);
}

TEST(pdi_uses_the_replacement_channel_and_its_program_code) {
    queue(START, 0, HONDA_MISS);
    queue(START, 1, HONDA_REPLY);
    packet(honda_pdi_id, sizeof(honda_pdi_id), false, HONDA_REPLY, 11);
    queue(SELECT, HONDA_PDI, HONDA_REPLY)->slot = 1;
    static const uint8_t ee[] = {0x25, 7, 0x8a, 0, 5, 1, 0x44};
    static const uint8_t program[] = {0x7d, 6, 0x34, 1, 0, 0x48};
    packet(ee, sizeof(ee), false, HONDA_REPLY, 7);
    packet(program, sizeof(program), false, HONDA_REPLY, 4);
    classification(1);
    vin_packet(0);
    run(VIN_OK);
}

TEST(pfi_id_misses_advance_logical_variants_without_new_wake_pulses) {
    queue(START, 0, HONDA_MISS);
    queue(START, 1, HONDA_MISS);
    queue(START, 2, HONDA_REPLY);
    packet(honda_pfi_id, sizeof(honda_pfi_id), false, HONDA_MISS, 0);
    packet(honda_pfi_id, sizeof(honda_pfi_id), false, HONDA_MISS, 0);
    packet(honda_pfi_id, sizeof(honda_pfi_id), false, HONDA_REPLY, 11);
    queue(SELECT, HONDA_PFI, HONDA_REPLY)->slot = 4;
    static const uint8_t ee[] = {0x25, 7, 0x72, 0, 5, 1, 0x5c};
    static const uint8_t program[] = {0x7d, 6, 0x36, 1, 0, 0x46};
    packet(ee, sizeof(ee), false, HONDA_REPLY, 7);
    packet(program, sizeof(program), false, HONDA_REPLY, 4);
    classification(4);
    vin_packet(0);
    run(VIN_OK);
}

TEST(fi_sid_bit_zero_alone_enables_the_range_read) {
    fi_prefix();
    steps[3].reply[2] = 1;
    memmove(steps + 5, steps + 4, 2 * sizeof(*steps));
    ++count;
    step_t *range = &steps[4];
    memset(range, 0, sizeof(*range));
    range->operation = READ;
    range->status = HONDA_REPLY;
    range->length = 5;
    range->received = 4;
    memcpy(range->request, "\x20\x05\xf0\x01\xea", 5);
    classification(0);
    vin_packet(0);
    run(VIN_OK);
}

TEST(classification_follows_mode2_pids_return_and_method5_order) {
    fi_prefix();
    packet(honda_mode2, sizeof(honda_mode2), true, HONDA_REPLY, 3);
    queue(DELAY, 110, HONDA_REPLY);
    packet(honda_pid1c, sizeof(honda_pid1c), true, HONDA_REPLY, 7);
    packet(honda_pid13, sizeof(honda_pid13), true, HONDA_MISS, 0);
    packet(honda_return, sizeof(honda_return), true, HONDA_MISS, 0);
    queue(STOP, HONDA_STOP_COMMS, HONDA_REPLY);
    queue(START, 0, HONDA_REPLY);
    queue(STOP, HONDA_STOP_METHOD5, HONDA_REPLY);
    queue(START, 0, HONDA_REPLY);
    vin_packet(0);
    run(VIN_OK);
}

TEST(classification_transport_errors_stop_before_the_vin) {
    fi_prefix();
    packet(honda_mode2, sizeof(honda_mode2), true, HONDA_ERROR, 0);
    run(VIN_IO_ERROR);
}
TEST(a_fault_never_authorizes_the_next_engine_or_a_vin_read) {
    queue(START, 0, HONDA_REPLY);
    packet(honda_fi_id, sizeof(honda_fi_id), false, HONDA_ERROR, 0);
    run(VIN_IO_ERROR);
}
TEST(pending_repeats_only_e2_on_the_identified_channel) {
    fi_prefix();
    classification(0);
    vin_packet(255);
    vin_packet(255);
    vin_packet(0);
    run(VIN_OK);
}
TEST(missing_vin_never_broadens_the_search) {
    fi_prefix();
    classification(0);
    vin_packet(1);
    run(VIN_MISSING);
}

TEST(unavailable_and_corrupt_vins_do_not_repeat_e2) {
    fi_prefix();
    classification(0);
    vin_packet(2);
    run(VIN_UNAVAILABLE);
}

TEST(a_corrupt_e2_checksum_is_not_a_pending_response) {
    fi_prefix();
    classification(0);
    step_t *step = vin_packet(255);
    step->reply[step->received - 1] ^= 1;
    run(VIN_INVALID);
}
TEST(failed_close_discards_the_candidate) {
    fi_prefix();
    classification(0);
    vin_packet(0);
    clean_close = false;
    run(VIN_IO_ERROR);
}
TEST(disconnect_during_close_discards_the_candidate) {
    fi_prefix();
    classification(0);
    vin_packet(0);
    lose_on_close = true;
    run(VIN_CANCELLED);
}
TEST(e2_requires_a_complete_field_and_checksum) {
    step_t step = {0};
    e2_reply(&step, 0);
    vin_result_t out;
    bool pending;
    TEST_ASSERT_EQUAL_INT(
        VIN_OK, honda_vin_decode(step.reply, step.received, &out, &pending));
    TEST_ASSERT_FALSE(pending);
    for (size_t length = 0; length < step.received; ++length) {
        TEST_ASSERT_EQUAL_INT(
            VIN_INVALID, honda_vin_decode(step.reply, length, &out, &pending));
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    step.reply[step.received - 1] ^= 1;
    TEST_ASSERT_EQUAL_INT(
        VIN_INVALID,
        honda_vin_decode(step.reply, step.received, &out, &pending));
}
