/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "board_features.h"
#include "fake_clock.h"
#include "honda_can.h"
#include "honda_kline.h"
#include "obd_can.h"
#include "obd_j1850.h"
#include "obd_kline.h"
#include "td_test.h"
#include "vif.h"

static bool live, cancel_can, abort_pending, abort_can, abort_kline, abort_obd,
    abort_uds;
static vin_status_t observe_status, obd_status, uds_status;
static unsigned observe_calls, obd_calls, uds_calls, bitrate;
static vin_status_t can_status, kline_status;
static unsigned can_calls, kline_calls, elapsed;
static unsigned obd_kline_calls;
static vin_status_t obd_kline_status;
static unsigned j1850_calls;
static vin_status_t j1850_status;
static bool abort_j1850;

void td_setup(void) {
    fake_clock_reset();
    live = true;
    cancel_can = false;
    abort_pending = abort_can = abort_kline = false;
    can_calls = kline_calls = elapsed = 0;
    observe_status = VIN_OK;
    obd_status = VIN_ABSENT;
    uds_status = VIN_ABSENT;
    observe_calls = obd_calls = uds_calls = 0;
    bitrate = 500000;
    abort_obd = abort_uds = false;
    can_status = VIN_NO_ENGINE;
    kline_status = VIN_OK;
    obd_kline_calls = 0;
    obd_kline_status = VIN_ABSENT;
    j1850_calls = 0;
    j1850_status = VIN_ABSENT;
    abort_j1850 = false;
}
static bool current(uint32_t generation) { return live && generation == 12; }
static bool poll(void *ctx) { return live; }
bool vif_shell_abort_pending(void) { return abort_pending; }
static const vin_owner_t owner = {
    .generation = 12, .current = current, .poll = poll};

vin_status_t vin_can_observe(const vin_owner_t *request, bool allow_250,
                             vin_can_observation_t *out) {
    ++observe_calls;
    TEST_ASSERT_TRUE(allow_250);
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    *out = (vin_can_observation_t){
        .owner = *request, .bitrate = bitrate, .deadline = 60000000};
    return observe_status;
}

vin_status_t obd_can_read(const vin_can_observation_t *seen,
                          vin_result_t *out) {
    TEST_ASSERT_EQUAL_INT(bitrate == 500000, can_calls);
    if (can_calls)
        TEST_ASSERT_EQUAL_INT(VIN_NO_ENGINE, can_status);
    ++obd_calls;
    TEST_ASSERT_EQUAL_INT(bitrate, seen->bitrate);
    TEST_ASSERT_TRUE(seen->owner.poll(seen->owner.ctx));
    if (abort_obd)
        abort_pending = true;
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    return obd_status;
}

vin_status_t uds_can_read(const vin_can_observation_t *seen,
                          vin_result_t *out) {
    ++uds_calls;
    TEST_ASSERT_EQUAL_INT(1, obd_calls);
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, obd_status);
    TEST_ASSERT_EQUAL_INT(bitrate, seen->bitrate);
    TEST_ASSERT_TRUE(seen->owner.poll(seen->owner.ctx));
    if (abort_uds)
        abort_pending = true;
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    return uds_status;
}

vin_status_t honda_can_read_observed(const vin_can_observation_t *seen,
                                     vin_result_t *out) {
    const vin_owner_t *request = &seen->owner;
    TEST_ASSERT_EQUAL_INT(500000, seen->bitrate);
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
vin_status_t obd_j1850_read(const vin_owner_t *request, vin_result_t *out) {
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, observe_status);
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    ++j1850_calls;
    memcpy(out->text, "1M8GDM9AXKP042788", 18);
    fake_clock_advance_ms(elapsed);
    if (abort_j1850)
        abort_pending = true;
    return j1850_status;
}

vin_status_t honda_kline_read(const vin_owner_t *request, vin_result_t *out) {
    if (observe_status == VIN_ABSENT) {
        TEST_ASSERT_EQUAL_INT(OPENDIAG_HAS_J1850, j1850_calls);
        TEST_ASSERT_EQUAL_INT(VIN_ABSENT, j1850_status);
    } else {
        TEST_ASSERT_EQUAL_INT(1, uds_calls);
        TEST_ASSERT_EQUAL_INT(VIN_ABSENT, uds_status);
    }
    ++kline_calls;
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    if (abort_kline)
        abort_pending = true;
    return kline_status;
}

vin_status_t obd_kline_read(const vin_owner_t *request, vin_result_t *out) {
    ++obd_kline_calls;
    TEST_ASSERT_EQUAL_INT(1, kline_calls);
    TEST_ASSERT_EQUAL_INT(VIN_NO_ENGINE, kline_status);
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    memcpy(out->text, "1HGEJ6622TA000001", 18);
    return obd_kline_status;
}

TEST(generic_kline_is_only_after_a_clean_honda_engine_miss) {
    kline_status = VIN_NO_ENGINE;
    obd_kline_status = VIN_OK;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, obd_kline_calls);
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    const vin_status_t terminal[] = {
        VIN_OK,      VIN_MISSING,          VIN_UNAVAILABLE,
        VIN_INVALID, VIN_NEEDS_CORRECTION, VIN_IO_ERROR,
        VIN_BUSY,    VIN_CANCELLED,        VIN_CONFLICT,
        VIN_TIMEOUT, VIN_UNRESOLVED,       VIN_ABSENT};
    for (unsigned i = 0; i < sizeof(terminal) / sizeof(terminal[0]); ++i) {
        td_setup();
        kline_status = terminal[i];
        TEST_ASSERT_EQUAL_INT(kline_status, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(0, obd_kline_calls);
    }
    td_setup();
    kline_status = VIN_NO_ENGINE;
    abort_kline = true;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, obd_kline_calls);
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

TEST(only_clean_hds_mode09_and_uds_misses_permit_kline) {
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, can_calls);
    TEST_ASSERT_EQUAL_INT(1, kline_calls);
    TEST_ASSERT_EQUAL_INT(1, observe_calls);
    TEST_ASSERT_EQUAL_INT(1, obd_calls);
    TEST_ASSERT_EQUAL_INT(1, uds_calls);
    TEST_ASSERT_EQUAL_INT(0, j1850_calls);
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
        TEST_ASSERT_EQUAL_INT(0, obd_calls);
        TEST_ASSERT_EQUAL_INT(0, uds_calls);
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

TEST(generic_can_success_is_only_after_an_eligible_hds_miss) {
    obd_status = VIN_OK;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, can_calls);
    TEST_ASSERT_EQUAL_INT(1, obd_calls);
    TEST_ASSERT_EQUAL_INT(0, uds_calls);
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
}
TEST(observed_250_uses_generic_can_without_a_500k_hds_open) {
    bitrate = 250000;
    obd_status = VIN_OK;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, can_calls);
    TEST_ASSERT_EQUAL_INT(1, obd_calls);
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
}
TEST(quiet_can_skips_can_readers_but_faults_do_not_fallback) {
    observe_status = VIN_ABSENT;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, can_calls);
    TEST_ASSERT_EQUAL_INT(0, obd_calls);
    TEST_ASSERT_EQUAL_INT(0, uds_calls);
    TEST_ASSERT_EQUAL_INT(OPENDIAG_HAS_J1850, j1850_calls);
    TEST_ASSERT_EQUAL_INT(1, kline_calls);
    td_setup();
    observe_status = VIN_IO_ERROR;
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, can_calls);
    TEST_ASSERT_EQUAL_INT(0, obd_calls);
    TEST_ASSERT_EQUAL_INT(0, uds_calls);
    TEST_ASSERT_EQUAL_INT(0, j1850_calls);
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
}

TEST(observed_can_at_either_rate_never_permits_j1850) {
    for (unsigned slow = 0; slow < 2; ++slow) {
        td_setup();
        bitrate = slow ? 250000 : 500000;
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(0, j1850_calls);
        TEST_ASSERT_EQUAL_INT(1, kline_calls);
    }
}

#if OPENDIAG_HAS_J1850
TEST(only_a_clean_j1850_miss_can_yield_to_honda_kline) {
    const vin_status_t terminal[] = {
        VIN_OK,          VIN_INVALID,          VIN_CONFLICT,
        VIN_UNAVAILABLE, VIN_NEEDS_CORRECTION, VIN_CANCELLED,
        VIN_BUSY,        VIN_TIMEOUT,          VIN_IO_ERROR};
    for (unsigned i = 0; i < sizeof(terminal) / sizeof(terminal[0]); ++i) {
        td_setup();
        observe_status = VIN_ABSENT;
        j1850_status = terminal[i];
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(j1850_status, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(1, j1850_calls);
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_STRING(
            j1850_status == VIN_OK ? "1M8GDM9AXKP042788" : "", out.text);
    }
}

TEST(j1850_obeys_the_original_scan_deadline_and_cancellation) {
    for (unsigned timeout = 0; timeout < 2; ++timeout) {
        td_setup();
        observe_status = VIN_ABSENT;
        j1850_status = timeout ? VIN_OK : VIN_ABSENT;
        elapsed = timeout ? 60000 : 0;
        abort_j1850 = !timeout;
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(timeout ? VIN_TIMEOUT : VIN_CANCELLED,
                              vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(1, j1850_calls);
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
}
#endif
TEST(generic_faults_pending_and_invalid_fields_never_yield_to_kline) {
    const vin_status_t statuses[] = {
        VIN_UNAVAILABLE, VIN_INVALID,  VIN_CONFLICT,  VIN_TIMEOUT,
        VIN_BUSY,        VIN_IO_ERROR, VIN_CANCELLED, VIN_NEEDS_CORRECTION};
    for (unsigned i = 0; i < sizeof(statuses) / sizeof(statuses[0]); ++i) {
        td_setup();
        obd_status = statuses[i];
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(obd_status, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_INT(0, uds_calls);
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    td_setup();
    abort_obd = true;
    obd_status = VIN_OK;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
    TEST_ASSERT_EQUAL_INT(0, uds_calls);
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(cancellation_after_a_clean_mode09_miss_cannot_open_uds) {
    abort_obd = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, obd_calls);
    TEST_ASSERT_EQUAL_INT(0, uds_calls);
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}

TEST(uds_success_follows_clean_mode09_at_both_observed_rates) {
    for (unsigned slow = 0; slow < 2; ++slow) {
        td_setup();
        bitrate = slow ? 250000 : 500000;
        uds_status = VIN_OK;
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(VIN_OK, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(!slow, can_calls);
        TEST_ASSERT_EQUAL_INT(1, obd_calls);
        TEST_ASSERT_EQUAL_INT(1, uds_calls);
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    }
}

TEST(uds_terminal_results_and_cancellation_never_permit_kline) {
    const vin_status_t statuses[] = {VIN_INVALID,     VIN_NEEDS_CORRECTION,
                                     VIN_UNAVAILABLE, VIN_TIMEOUT,
                                     VIN_CONFLICT,    VIN_BUSY,
                                     VIN_IO_ERROR,    VIN_CANCELLED};
    for (unsigned i = 0; i < sizeof(statuses) / sizeof(statuses[0]); ++i) {
        td_setup();
        uds_status = statuses[i];
        vin_result_t out;
        TEST_ASSERT_EQUAL_INT(uds_status, vin_read(&owner, &out));
        TEST_ASSERT_EQUAL_INT(1, uds_calls);
        TEST_ASSERT_EQUAL_INT(0, kline_calls);
        TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    }
    td_setup();
    uds_status = VIN_OK;
    abort_uds = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, vin_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, kline_calls);
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
}
