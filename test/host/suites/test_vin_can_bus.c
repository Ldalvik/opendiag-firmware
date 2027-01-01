/* SPDX-License-Identifier: GPL-3.0-only */
#include "vin_can_harness.h"

TEST(past_timestamps_keep_their_epoch_across_driver_clock_rollover) {
    fake_clock_advance_ms(UINT32_MAX / 1000);
    int64_t before = esp_timer_get_time();
    fake_clock_advance_ms(1);
    int64_t after = esp_timer_get_time();
    TEST_ASSERT(before < UINT32_MAX && after > UINT32_MAX);
    TEST_ASSERT(vin_can_at((uint32_t)before) == before);
    TEST_ASSERT(vin_can_at((uint32_t)after) == after);
}

TEST(observation_tries_500_then_250_without_any_transmission) {
    vc_event(2, 0, 0x123, (uint8_t[8]){1});
    vin_can_observation_t seen;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(250000, seen.bitrate);
    TEST_ASSERT_EQUAL_INT(500000, vc.config[0].bitrate);
    TEST_ASSERT_EQUAL_INT(250000, vc.config[1].bitrate);
    TEST_ASSERT_TRUE(vc.config[0].listen_only);
    TEST_ASSERT_TRUE(vc.config[1].listen_only);
    TEST_ASSERT_EQUAL_INT(2, vc.closes);
    TEST_ASSERT_EQUAL_INT(0, vc.sends);
    TEST_ASSERT_FALSE(vc.held);
}
TEST(one_500k_broadcast_is_enough_and_quiet_observations_are_not_reused) {
    vc_event(1, 0, 0x123, (uint8_t[8]){1});
    vin_can_observation_t seen;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(500000, seen.bitrate);
    TEST_ASSERT_EQUAL_INT(1, vc.opens);
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(0, seen.bitrate);
    TEST_ASSERT_EQUAL_INT(3, vc.opens);
}
TEST(quiet_bus_and_existing_claims_never_produce_an_observation) {
    vin_can_observation_t seen;
    TEST_ASSERT_EQUAL_INT(VIN_ABSENT, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(0, seen.bitrate);
    TEST_ASSERT_EQUAL_INT(0, vc.sends);
    td_setup();
    vc.held = true;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(0, vc.opens);
    TEST_ASSERT_EQUAL_INT(0, vc.closes);
    td_setup();
    vc.aux = true;
    TEST_ASSERT_EQUAL_INT(VIN_BUSY, vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_EQUAL_INT(0, vc.opens);
}
TEST(diagnostic_traffic_receive_loss_and_failed_close_never_authorize_tx) {
    for (unsigned fault = 0; fault < 4; ++fault) {
        td_setup();
        vc_event_t *e = vc_event(1, 0, fault ? 0x123 : 0x7e8, (uint8_t[8]){1});
        if (fault == 1)
            e->lost = true;
        if (fault == 2)
            e->status = BUS_RX_BUFFER_OVERFLOW;
        if (fault == 3)
            vc.fail_close = 1;
        vin_can_observation_t seen;
        TEST_ASSERT_EQUAL_INT(fault ? VIN_IO_ERROR : VIN_CONFLICT,
                              vin_can_observe(&vc_owner, true, &seen));
        TEST_ASSERT_EQUAL_INT(0, seen.bitrate);
        TEST_ASSERT_EQUAL_INT(0, vc.sends);
    }
}
TEST(cancelled_or_expired_owners_cannot_open_a_new_claim) {
    vin_can_observation_t seen;
    vc.cancel_at = 50;
    TEST_ASSERT_EQUAL_INT(VIN_CANCELLED,
                          vin_can_observe(&vc_owner, true, &seen));
    TEST_ASSERT_FALSE(vc.held);
    TEST_ASSERT_EQUAL_INT(1, vc.opens);
    td_setup();
    vin_can_bus_t bus;
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_init(&bus, &vc_owner, 0));
    TEST_ASSERT_EQUAL_INT(VIN_TIMEOUT, vin_can_open(&bus, 500000, false));
    TEST_ASSERT_EQUAL_INT(0, vc.opens);
}

TEST(shared_send_uses_the_claim_and_records_confirmed_completion) {
    vin_can_observation_t seen = vc_seen(500000);
    vin_can_bus_t bus;
    TEST_ASSERT_EQUAL_INT(VIN_OK,
                          vin_can_init(&bus, &seen.owner, seen.deadline));
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_open(&bus, seen.bitrate, false));
    const struct can_frame frame = {.id = 0x7df, .dlc = 8, .data = {2, 9, 2}};
    vc_write(frame.id, frame.data);
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_send(&bus, &frame, true));
    TEST_ASSERT_EQUAL_INT(vc.tx_end, bus.tx_us);
    TEST_ASSERT_EQUAL_INT(VIN_OK, vin_can_close(&bus, VIN_OK));
    TEST_ASSERT_FALSE(vc.held);
}
