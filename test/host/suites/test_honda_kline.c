/* SPDX-License-Identifier: GPL-3.0-only */
#include <string.h>
#include "honda_kline.h"
#include "kline_honda.h"
#include "td_test.h"
#include "vif.h"
#include "vin_read.h"

static bool held, live, foreign_owner, fail_config, fail_close, lose_on_close;
static bool abort_pending;
static unsigned abort_read;
static unsigned opens, closes, reads, starts;

void td_setup(void) {
    held = foreign_owner = fail_config = fail_close = lose_on_close = false;
    live = true;
    abort_pending = false;
    abort_read = 0;
    opens = closes = reads = starts = 0;
}
static bool current(uint32_t generation) { return live && generation == 12; }
static bool poll(void *ctx) { return live; }
bool vif_shell_abort_pending(void) { return abort_pending; }
static const vin_owner_t owner = {
    .generation = 12, .current = current, .poll = poll};

vif_bus_t vif_bus_current(vif_owner_t who, vif_bus_t bus) {
    return held ? VIF_BUS_KLINE : VIF_BUS_NONE;
}
esp_err_t vif_bus_open(vif_owner_t who, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, who);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_KLINE, bus);
    ++opens;
    if (foreign_owner)
        return ESP_ERR_INVALID_STATE;
    TEST_ASSERT_FALSE(held);
    held = true;
    return ESP_OK;
}
esp_err_t vif_bus_close(vif_owner_t who, vif_bus_t bus) {
    TEST_ASSERT_TRUE(held);
    ++closes;
    if (lose_on_close)
        live = false;
    if (fail_close)
        return ESP_FAIL;
    held = false;
    return ESP_OK;
}
int vif_bus_param_set(vif_owner_t who, vif_bus_t bus, bus_param_t parameter,
                      uint32_t value) {
    TEST_ASSERT_TRUE(held);
    return fail_config ? BUS_ERR_UNSUPPORTED : 0;
}
int vif_bus_ioctl(vif_owner_t who, vif_bus_t bus, bus_ioctl_t operation,
                  const void *in, void *out) {
    TEST_ASSERT_EQUAL_INT(BUS_IOCTL_KLINE_HONDA, operation);
    TEST_ASSERT_TRUE(held);
    const kline_honda_call_t *request = in;
    TEST_ASSERT_EQUAL_INT(12, request->generation);
    TEST_ASSERT_TRUE(request->current(12));
    TEST_ASSERT_TRUE(request->poll(request->ctx));
    kline_honda_call_t *reply = out;
    reply->result = HONDA_REPLY;
    reply->received = 0;
    if (request->operation == KLINE_HONDA_START)
        ++starts;
    if (request->operation != KLINE_HONDA_READ)
        return 0;
    ++reads;
    if (abort_read == reads)
        abort_pending = true;
    uint8_t service = request->request[2];
    if (request->length == 3) {
        reply->result = HONDA_MISS; /* Completed mode-2 miss. */
    } else if (service == 0xe2) {
        reply->received = 23;
        reply->reply[0] = 5;
        reply->reply[1] = 23;
        reply->reply[2] = 0;
        reply->reply[3] = 0;
        reply->reply[4] = 17;
        memcpy(reply->reply + 5, "1HGEJ6622TA000001", 17);
        uint8_t sum = 0;
        for (unsigned i = 0; i < 22; ++i)
            sum += reply->reply[i];
        reply->reply[22] = -sum;
    } else {
        reply->received = service == 0x78 ? 8 : 4;
        memset(reply->reply, 0, reply->received);
    }
    return 0;
}

TEST(a_read_owns_and_releases_one_fresh_shell_claim) {
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_OK, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_STRING("1HGEJ6622TA000001", out.text);
    TEST_ASSERT_EQUAL_INT(1, opens);
    TEST_ASSERT_EQUAL_INT(1, closes);
    TEST_ASSERT_EQUAL_INT(2, starts);
    TEST_ASSERT_EQUAL_INT(6, reads);
    TEST_ASSERT_FALSE(held);
}
TEST(an_existing_shell_session_is_never_replaced_or_closed) {
    held = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, opens);
    TEST_ASSERT_EQUAL_INT(0, closes);
    TEST_ASSERT_TRUE(held);
}
TEST(a_link_owner_conflict_does_not_close_the_other_claim) {
    foreign_owner = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, closes);
}
TEST(configuration_failure_releases_the_new_claim_without_sending) {
    fail_config = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(1, closes);
    TEST_ASSERT_EQUAL_INT(0, reads);
    TEST_ASSERT_FALSE(held);
}
TEST(failed_cleanup_or_changed_terminal_never_returns_a_vin) {
    fail_close = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_IO_ERROR, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_TRUE(held);
}
TEST(a_disconnected_requester_never_opens_the_bus) {
    live = false;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, opens);
}
TEST(a_terminal_change_during_close_discards_the_vin) {
    lose_on_close = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_FALSE(held);
}

TEST(a_pending_release_stops_kline_without_servicing_inside_the_ioctl) {
    abort_pending = true;
    vin_result_t out;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, opens);
    abort_pending = false;
    abort_read = 6; /* Arrives with the complete E2 response. */
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED, honda_kline_read(&owner, &out));
    TEST_ASSERT_EQUAL_INT(0, out.text[0]);
    TEST_ASSERT_FALSE(held);
    TEST_ASSERT_TRUE(abort_pending);
}
