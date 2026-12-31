/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "fake_clock.h"
#include "honda_can.h"
#include "honda_kline.h"
#include "td_test.h"
#include "vif.h"

static bool live, cancel_can, abort_pending, abort_can, abort_kline;
static vin_status_t can_status, kline_status;
static unsigned can_calls, kline_calls, elapsed;

void td_setup(void) {
    fake_clock_reset();
    live = true;
    cancel_can = false;
    abort_pending = abort_can = abort_kline = false;
    can_calls = kline_calls = elapsed = 0;
    can_status = VIN_NO_ENGINE;
    kline_status = VIN_OK;
}
static bool current(uint32_t generation) { return live && generation == 12; }
static bool poll(void *ctx) { return live; }
bool vif_shell_abort_pending(void) { return abort_pending; }
static const vin_owner_t owner = {
    .generation = 12, .current = current, .poll = poll};

vin_status_t honda_can_read(const vin_owner_t *request, vin_result_t *out) {
    ++can_calls;
    TEST_ASSERT_EQUAL_INT(12, request->generation);
    TEST_ASSERT_TRUE(request->current(12));
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    fake_clock_advance_ms(elapsed);
    if (cancel_can)
        live = false;
    if (abort_can)
        abort_pending = true;
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    return can_status;
}
vin_status_t honda_kline_read(const vin_owner_t *request, vin_result_t *out) {
    ++kline_calls;
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    if (abort_kline)
        abort_pending = true;
    return kline_status;
}

TEST(pending_vif_recovery_cancels_before_open_or_at_either_reader) {
    for (unsigned stage = 0; stage < 3; ++stage) {
        td_setup();
        abort_pending = stage == 0;
        abort_can = stage == 1;
        abort_kline = stage == 2;
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(stage != 0, can_calls);
        TEST_ASSERT_EQUAL_INT(stage == 2, kline_calls);
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
        TEST_ASSERT_TRUE(abort_pending);
    }
}

TEST(only_a_clean_can_engine_miss_permits_kline) {
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, can_calls);
    TEST_ASSERT_EQUAL_INT(1, kline_calls);
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
}
TEST(all_can_terminal_outcomes_end_the_scan) {
    const vin_status_t statuses[] = {VIN_OK,
                                     VIN_MISSING,
                                     VIN_UNAVAILABLE,
                                     VIN_INVALID,
                                     VIN_NEEDS_CORRECTION,
                                     VIN_CANCELLED,
                                     VIN_IO_ERROR,
                                     VIN_BUSY,
                                     VIN_UNRESOLVED,
                                     VIN_CONFLICT,
                                     VIN_TIMEOUT};
    for (unsigned i = 0; i < sizeof(statuses) / sizeof(statuses[0]); ++i) {
        td_setup();
        can_status = statuses[i];
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(can_status, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        if (can_status != VIN_OK)
            TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
}
TEST(a_changed_owner_or_expired_scan_cannot_fallback_or_publish) {
    for (unsigned timeout = 0; timeout < 2; ++timeout) {
        td_setup();
        elapsed = timeout ? 60000 : 0;
        cancel_can = !timeout;
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(timeout ? VIN_TIMEOUT : VIN_CANCELLED,
                              vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
}
TEST(invalid_or_disconnected_requests_never_open_a_transport) {
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_INVALID, vin_read(NULL, &out));
    live = false;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, can_calls);
}
