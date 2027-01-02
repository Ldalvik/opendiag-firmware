/* SPDX-License-Identifier: GPL-3.0-only */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "esp_timer.h"
#include "fake_clock.h"
#include "micu_command.h"
#include "td_test.h"
#include "vif.h"

/* Host stdin may block. The shell's console is nonblocking on target. */
static int input;
static int next_input(void);
#undef getchar
#define getchar() next_input()
#include "micu_vif.c"
#undef getchar

static const uint8_t wake[] = {0x81, 0x46, 0xf0, 0x81, 0x38};
static const uint8_t local[] = {0x80, 0x10, 0xf0, 3, 0x21, 0, 1, 0xa5};

static struct {
    bool held, busy, no_inverse, bad_settle, recover, wrong_keys;
    bool replay, cancel_on_rx, disconnect_on_wake, fail_read, wrong_wake_width;
    uint8_t reply[12];
    unsigned opens, closes, settled, close_failures;
    bus_param_t param;
    uint32_t value, p3, p4, w4, w5;
    bus_stats_t stats;
    bus_tx_result_t tx;
    bus_msg_t rx;
    uint32_t seq, baud;
    const char *text;
    bool lighting, disconnect_in_dialog, quiet_start, stop_on_settle;
    unsigned starts, stops, maintenance;
    int64_t stop_at, duplicate_at, released_at;
    bool cancel_dialog, repeat_start, repeat_stop, maintenance_race,
        damaged_tail;
} peer;
static channel_t channel;
static uint32_t generation;

static int next_input(void) {
    if (peer.stop_at && esp_timer_get_time() >= peer.stop_at) {
        peer.stop_at = 0;
        if (peer.disconnect_in_dialog)
            ++generation;
        peer.text = peer.cancel_dialog ? "\003" : "off\n";
    }
    return peer.text && *peer.text ? *peer.text++ : input;
}

bool usb_cdc_get_line_status(int itf) { return itf == USB_CDC_INTERFACE_SHELL; }
uint32_t usb_cdc_line_generation(int itf) { return generation; }

static void reset(void) {
    memset(&peer, 0, sizeof peer);
    channel = (channel_t){0};
    generation = 0;
    peer.baud = 10400;
    input = EOF;
    fake_clock_reset();
}

bool vif_shell_abort_pending(void) { return peer.recover; }

vif_bus_t vif_bus_current(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_EQUAL_INT(VIF_OWNER_SHELL, owner);
    TEST_ASSERT_EQUAL_INT(VIF_BUS_KLINE, bus);
    return peer.held ? VIF_BUS_KLINE : VIF_BUS_NONE;
}

bool vif_bus_is_open(vif_owner_t owner, vif_bus_t bus) {
    return vif_bus_current(owner, bus) == bus;
}

esp_err_t vif_bus_open(vif_owner_t owner, vif_bus_t bus,
                       const vif_bus_cfg_t *cfg) {
    TEST_ASSERT_FALSE(vif_bus_is_open(owner, bus));
    ++peer.opens;
    peer.seq = 0;
    peer.held = true;
    return ESP_OK;
}

esp_err_t vif_bus_close(vif_owner_t owner, vif_bus_t bus) {
    TEST_ASSERT_TRUE(vif_bus_is_open(owner, bus));
    if (++peer.closes <= peer.close_failures)
        return ESP_FAIL;
    peer.held = false;
    return ESP_OK;
}

int vif_bus_param_set(vif_owner_t owner, vif_bus_t bus, bus_param_t p,
                      uint32_t val) {
    peer.param = p;
    peer.value = val;
    if (p == BUS_P_K_LINE_ONLY && peer.busy)
        return BUS_ERR_BUS_BUSY;
    if (p == BUS_P_P3_MIN)
        peer.p3 = val;
    if (p == BUS_P_P4_MIN)
        peer.p4 = val;
    if (p == BUS_P_W4_MIN)
        peer.w4 = val;
    if (p == BUS_P_W5_MIN)
        peer.w5 = val;
    return 0;
}

int vif_bus_param_get(vif_owner_t owner, vif_bus_t bus, bus_param_t p,
                      uint32_t *out) {
    TEST_ASSERT_EQUAL_INT(peer.param, p);
    *out = peer.value + (p == BUS_P_TWUP && peer.wrong_wake_width);
    return 0;
}

int vif_bus_stats(vif_bus_t bus, bus_stats_t *out) {
    *out = peer.stats;
    return 0;
}

/* Supply a complete scan through the same entry point as the shell. */
static void reply(uint8_t address, uint8_t local_id) {
    uint8_t *p = peer.reply;
    size_t n = address == 0x46 ? 7 : 12;
    memset(p, 0, sizeof peer.reply);
    p[0] = 0x80 + n - 4;
    p[1] = 0xf0;
    p[2] = address;
    p[3] = address == 0x46 ? 0xc1 : 0x61;
    p[4] = address == 0x46 ? 0xda : local_id;
    p[5] = address == 0x46 ? 0x8f : local_id == 0x14 ? address : 0;
    if (peer.lighting && local_id == 0x14)
        memcpy(p + 5, address == 0x13 ? "080TA0" : "140T5A", 6);
    for (size_t i = 0; i + 1 < n; ++i)
        p[n - 1] += p[i];
    fake_clock_advance_ms(3);
    peer.rx = (bus_msg_t){.len = n,
                          .sequence = peer.seq + 1,
                          .timestamp_us = (uint32_t)esp_timer_get_time()};
}

int vif_bus_ioctl(vif_owner_t owner, vif_bus_t bus, bus_ioctl_t op,
                  const void *in, void *out) {
    TEST_ASSERT_TRUE(vif_bus_is_open(owner, bus));
    if (op == BUS_IOCTL_KLINE_SETTLE) {
        TEST_ASSERT_EQUAL_INT(peer.seq, *(const uint32_t *)in);
        ++peer.settled;
        if (peer.stop_on_settle)
            peer.text = "off\n";
        return peer.bad_settle || (peer.damaged_tail && peer.stops)
                   ? BUS_ERR_RX_PENDING
                   : 0;
    }
    if (op == BUS_IOCTL_GET_LINK) {
        *(bus_link_t *)out =
            (bus_link_t){.connected = true,
                         .baud = peer.baud,
                         .key = {0xda, peer.wrong_keys ? 0x12 : 0x8f},
                         .address = 0x46};
        return 0;
    }
    bus_init_t *q = out;
    TEST_ASSERT_TRUE(q->micu_wake);
    TEST_ASSERT_TRUE(q->micu_current(q->micu_generation));
    TEST_ASSERT_EQUAL_INT(peer.seq, q->micu_sequence);
    if (peer.disconnect_on_wake) {
        ++generation;
        TEST_ASSERT_FALSE(q->micu_current(q->micu_generation));
        return BUS_ERR_RX_PENDING;
    }
    TEST_ASSERT_EQUAL_INT(0x46, q->address);
    if (op == BUS_IOCTL_FIVE_BAUD_INIT) {
        peer.stats.init_no_addr += peer.no_inverse;
        q->key[0] = 0xda;
        q->key[1] = peer.wrong_keys ? 0x12 : 0x8f;
        return 0;
    }
    TEST_ASSERT_EQUAL_INT(BUS_IOCTL_FAST_INIT, op);
    TEST_ASSERT_TRUE(q->raw_response && q->no_response);
    TEST_ASSERT_EQUAL_INT(BUS_TX_NO_CHECKSUM, q->tx_flags);
    TEST_ASSERT_EQUAL_INT(sizeof wake, q->msg_len);
    TEST_ASSERT_EQUAL_MEM(wake, q->msg, sizeof wake);
    ++peer.stats.rx_break;
    q->tx_end_us = (uint32_t)esp_timer_get_time();
    fake_clock_advance_ms(2);
    if (peer.replay)
        reply(0x46, 0);
    return 0;
}

int vif_bus_submit(vif_owner_t owner, vif_bus_t bus, const bus_msg_t *msg,
                   uint32_t flags, uint32_t sequence) {
    TEST_ASSERT_EQUAL_INT(peer.seq, sequence);
    TEST_ASSERT_EQUAL_INT(BUS_TX_NO_CHECKSUM | BUS_TX_CHECK_RX, flags);
    if (!peer.replay)
        TEST_ASSERT_EQUAL_MEM(local, msg->data, sizeof local);
    peer.tx.ended_us = (uint32_t)esp_timer_get_time();
    if (peer.lighting && msg->data[4] != 0x21) {
        const uint8_t *p = msg->data;
        TEST_ASSERT_EQUAL_INT(2, peer.opens);
        TEST_ASSERT_EQUAL_INT(1, peer.closes);
        TEST_ASSERT_EQUAL_INT(peer.p3 ? 0x13 : 0x10, p[1]);
        TEST_ASSERT(kline_frame_ok(p, msg->len));
        peer.tx.started = peer.tx.ended = peer.tx.complete = true;
        if (p[4] == 0x3e) {
            TEST_ASSERT_EQUAL_INT(7, msg->len);
            TEST_ASSERT_EQUAL_INT(2, p[5]);
            TEST_ASSERT_EQUAL_INT(1, peer.starts);
            TEST_ASSERT_EQUAL_INT(0, peer.stops);
            if (peer.maintenance_race) {
                peer.duplicate_at = peer.tx.ended_us;
                return BUS_ERR_RX_PENDING;
            }
            ++peer.maintenance;
            return 0;
        }
        bool stop = p[4] == 0x20;
        if (stop) {
            TEST_ASSERT_EQUAL_INT(6, msg->len);
            ++peer.stops;
            peer.released_at = peer.tx.ended_us;
            if (peer.repeat_stop)
                peer.duplicate_at = peer.released_at + 980000;
        } else {
            TEST_ASSERT_EQUAL_INT(13, msg->len);
            TEST_ASSERT_EQUAL_INT(0x30, p[4]);
            TEST_ASSERT_EQUAL_INT(0x1d, p[5]);
            ++peer.starts;
            if (peer.quiet_start)
                return 0;
            peer.stop_at = peer.tx.ended_us + 4600000;
            if (peer.repeat_start)
                peer.duplicate_at = peer.tx.ended_us + 3200000;
        }
        size_t n = stop ? 5 : 6;
        uint8_t b[] = {stop ? 0x81 : 0x82, 0xf0, p[1],
                       stop ? 0x60 : 0x70, 0x1d, 0};
        b[n - 1] = kline_checksum(b, n - 1);
        memcpy(peer.reply, b, n);
        fake_clock_advance_ms(3);
        peer.rx = (bus_msg_t){.len = n,
                              .sequence = peer.seq + 1,
                              .timestamp_us = (uint32_t)esp_timer_get_time()};
    } else if (peer.replay) {
        TEST_ASSERT_EQUAL_INT(8, msg->len);
        TEST_ASSERT_EQUAL_INT(0x21, msg->data[4]);
        peer.tx.started = peer.tx.ended = peer.tx.complete = true;
        reply(msg->data[1], msg->data[5]);
    }
    return 0;
}

int vif_bus_tx_wait(vif_owner_t owner, vif_bus_t bus) { return 0; }

bool vif_bus_tx_poll(vif_owner_t owner, vif_bus_t bus, bus_tx_result_t *out) {
    *out = peer.tx;
    return true;
}

int vif_bus_recv(vif_owner_t owner, vif_bus_t bus, bus_msg_t *msg,
                 TickType_t wait) {
    if (wait && peer.cancel_on_rx)
        input = 3;
    if (wait && peer.fail_read)
        ++peer.stats.rx_io_errors;
    if (peer.duplicate_at && esp_timer_get_time() >= peer.duplicate_at) {
        peer.rx = (bus_msg_t){.len = peer.stops ? 5 : 6,
                              .sequence = peer.seq + 1,
                              .timestamp_us = (uint32_t)peer.duplicate_at};
        peer.duplicate_at = 0;
    }
    if (!peer.rx.len) {
        fake_clock_advance_ms(wait);
        return BUS_ERR_TIMEOUT;
    }
    if (peer.rx.len > msg->cap)
        return BUS_ERR_NO_SPACE;
    if (peer.replay)
        memcpy(msg->data, peer.reply, peer.rx.len);
    msg->len = peer.rx.len;
    msg->status = peer.rx.status;
    msg->timestamp_us = peer.rx.timestamp_us;
    msg->sequence = peer.rx.sequence;
    peer.seq = msg->sequence;
    peer.stats.rx_bytes += msg->len;
    peer.rx.len = 0;
    return msg->len;
}

TEST(fast_wake_uses_tx_end_across_timer_wrap) {
    reset();
    peer.replay = true;
    fake_clock_advance_ms(UINT32_MAX / 1000 - 1);
    micu_result_t out;
    TEST_ASSERT_EQUAL_INT(MICU_OK, micu_vif_discover(MICU_CLASSIC, 0, &out));
    TEST_ASSERT_EQUAL_INT(110, peer.p3);
    TEST_ASSERT_EQUAL_INT(10, peer.p4);
    TEST_ASSERT_EQUAL_INT(0x13, out.gateway);
    TEST_ASSERT_EQUAL_INT(10, peer.seq);
    TEST_ASSERT_EQUAL_INT(1, peer.settled);
    TEST_ASSERT_FALSE(peer.held);
}

TEST(wake_timing_readback_must_match_before_the_first_pulse) {
    reset();
    peer.replay = true;
    peer.wrong_wake_width = true;
    micu_result_t out;
    TEST_ASSERT_EQUAL_INT(MICU_OPEN_FAILED,
                          micu_vif_discover(MICU_CLASSIC, 0, &out));
    TEST_ASSERT_EQUAL_INT(0, peer.stats.rx_break);
    TEST_ASSERT_EQUAL_INT(0, peer.seq);
    TEST_ASSERT_FALSE(peer.held);
}

TEST(preexisting_claim_and_busy_l_line_remain_untouched) {
    reset();
    micu_result_t out;
    peer.held = true;
    TEST_ASSERT_EQUAL_INT(MICU_OPEN_FAILED,
                          micu_vif_discover(MICU_CLASSIC, 0, &out));
    TEST_ASSERT_EQUAL_INT(0, peer.opens);
    TEST_ASSERT_EQUAL_INT(0, peer.closes);
    peer.held = false;
    peer.busy = true;
    TEST_ASSERT_EQUAL_INT(MICU_OPEN_FAILED,
                          micu_vif_discover(MICU_CLASSIC, 0, &out));
    TEST_ASSERT_FALSE(peer.held);
    TEST_ASSERT_EQUAL_INT(1, peer.closes);
}

TEST(retained_claim_cleanup_does_not_turn_failure_into_success) {
    reset();
    micu_result_t out;
    peer.replay = true;
    peer.close_failures = 1;
    TEST_ASSERT_EQUAL_INT(MICU_CLOSE_FAILED,
                          micu_vif_discover(MICU_COUNTED, 43, &out));
    TEST_ASSERT_FALSE(peer.held);
    TEST_ASSERT_EQUAL_INT(2, peer.closes);
    TEST_ASSERT_EQUAL_INT(0, peer.p3);
    TEST_ASSERT_EQUAL_INT(0, peer.p4);
}

TEST(slow_requires_current_inverse_and_measured_baud) {
    uint8_t keys[2];
    for (int i = 0; i < 5; ++i) {
        reset();
        peer.stats.init_no_addr = 2;
        peer.wrong_keys = i == 4;
        peer.no_inverse = i == 2;
        peer.baud = i == 3 ? 9600 : 10400;
        TEST_ASSERT_TRUE(
            open_channel(&channel, i ? MICU_COUNTED : MICU_CLASSIC));
        TEST_ASSERT_EQUAL_INT(i < 2, five_baud(&channel, 0x46, keys));
        TEST_ASSERT_EQUAL_INT(i ? 300 : 700, peer.w5);
        TEST_ASSERT_EQUAL_INT(i ? 50 : 25, peer.w4);
        TEST_ASSERT_EQUAL_INT(MICU_OK, close_channel(&channel));
    }
}

static void start_read(micu_family_t family) {
    reset();
    TEST_ASSERT_TRUE(open_channel(&channel, family));
    peer.tx =
        (bus_tx_result_t){.started = true, .ended = true, .complete = true};
    TEST_ASSERT_TRUE(send_frame(&channel, false, local, sizeof local));
}

TEST(only_classic_clean_reads_can_be_settled_empty) {
    micu_frame_t frame;
    for (int i = 0; i < 4; ++i) {
        start_read(i == 3 ? MICU_COUNTED : MICU_CLASSIC);
        peer.bad_settle = i == 1;
        if (i == 2)
            ++peer.stats.rx_bytes;
        micu_rx_t rx =
            receive_frame(&channel, MICU_WINDOW_DISCOVERY, 1100000, &frame);
        TEST_ASSERT_EQUAL_INT(i ? MICU_RX_ERROR : MICU_RX_SETTLED_EMPTY, rx);
        TEST_ASSERT_EQUAL_INT(i < 2, peer.settled);
        TEST_ASSERT_EQUAL_INT(i == 1 || i == 2 ? MICU_IO_ERROR : MICU_OK,
                              close_channel(&channel));
    }
}

TEST(stale_faulted_skipped_and_cancelled_receipts_fail) {
    for (int i = 0; i < 7; ++i) {
        start_read(MICU_COUNTED);
        peer.rx.len = 8;
        peer.rx.sequence = i == 0 ? 2 : 1;
        peer.rx.status = i == 1 ? BUS_RX_BUFFER_OVERFLOW : 0;
        peer.rx.timestamp_us = channel.tx_end_us - (i == 2);
        if (i == 3)
            ++peer.stats.rx_bad_checksum;
        if (i == 4)
            input = 3;
        peer.recover = i == 5;
        if (i == 6)
            ++generation;
        micu_frame_t frame;
        TEST_ASSERT_EQUAL_INT(
            MICU_RX_ERROR,
            receive_frame(&channel, MICU_WINDOW_DISCOVERY, 2000000, &frame));
        close_channel(&channel);
        TEST_ASSERT_FALSE(peer.held);
    }
}

TEST(uncertain_tx_cannot_start_a_receive_window) {
    reset();
    TEST_ASSERT_TRUE(open_channel(&channel, MICU_CLASSIC));
    peer.tx.started = true;
    peer.tx.complete = true;
    TEST_ASSERT_FALSE(send_frame(&channel, false, local, sizeof local));
    peer.tx.ended = true;
    peer.tx.status = BUS_ERR_ECHO;
    TEST_ASSERT_FALSE(send_frame(&channel, false, local, sizeof local));
    TEST_ASSERT_EQUAL_INT(MICU_OK, close_channel(&channel));
}

TEST(shell_validates_profile_and_exclusions_before_claiming_the_driver) {
    char *args[] = {"micu",   "discover", "classic", "2004",
                    "ACCORD", "skip-13",  "skip-14", "skip-72"};
    reset();
    peer.replay = true;
    micu_command(8, args);
    TEST_ASSERT_EQUAL_INT(1, peer.opens);
    TEST_ASSERT_EQUAL_INT(1, peer.closes);
    TEST_ASSERT_EQUAL_INT(10, peer.seq);
    args[7] = "skip-14";
    micu_command(8, args);
    args[4] = "UNKNOWN";
    micu_command(5, args);
    micu_command(4, args);
    TEST_ASSERT_EQUAL_INT(1, peer.opens);
}

TEST(counted_expiry_needs_a_poll_and_cannot_be_revived) {
    start_read(MICU_COUNTED);
    fake_clock_advance_ms(2000);
    micu_frame_t frame = {0};
    TEST_ASSERT_EQUAL_INT(
        MICU_RX_ERROR,
        receive_frame(&channel, MICU_WINDOW_DISCOVERY, 2000000, &frame));
    peer.rx = (bus_msg_t){
        .len = 7, .sequence = 1, .timestamp_us = channel.tx_end_us + 2000000};
    TEST_ASSERT_EQUAL_INT(
        MICU_RX_ERROR,
        receive_frame(&channel, MICU_WINDOW_DISCOVERY, 2000000, &frame));
    TEST_ASSERT_EQUAL_INT(7, peer.rx.len);
    TEST_ASSERT_TRUE(release(&channel));
}

TEST(queued_receipt_is_judged_by_arrival_time_across_timer_wrap) {
    for (int i = 0; i < 2; ++i) {
        reset();
        fake_clock_advance_ms(UINT32_MAX / 1000 - 5);
        TEST_ASSERT_EQUAL_INT(MICU_OPENED,
                              open_channel(&channel, MICU_COUNTED));
        TEST_ASSERT_EQUAL_INT(MICU_SENT,
                              send_frame(&channel, true, wake, sizeof wake));
        fake_clock_advance_ms(640);
        peer.rx = (bus_msg_t){.len = 7,
                              .sequence = 1,
                              .timestamp_us =
                                  channel.tx_end_us + (i ? 650000 : 642000)};
        fake_clock_advance_ms(10);
        micu_frame_t f = {0};
        TEST_ASSERT_EQUAL_INT(
            i ? MICU_RX_ERROR : MICU_RX_FRAME,
            receive_frame(&channel, MICU_WINDOW_WIRE, 650000, &f));
        if (!i)
            TEST_ASSERT_EQUAL_INT(642000, f.elapsed_us);
        TEST_ASSERT_EQUAL_INT(0, peer.rx.len);
        TEST_ASSERT_TRUE(release(&channel));
    }
}

TEST(cancel_fault_and_dirty_final_settle_never_publish_after_clean_release) {
    for (int i = 0; i < 4; i++) {
        reset();
        peer.replay = true;
        peer.cancel_on_rx = i == 0;
        peer.disconnect_on_wake = i == 1;
        peer.fail_read = i == 2;
        peer.bad_settle = i == 3;
        micu_result_t scan;
        TEST_ASSERT_EQUAL_INT(i < 2 ? MICU_CANCELLED : MICU_IO_ERROR,
                              micu_vif_discover(MICU_COUNTED, 43, &scan));
        TEST_ASSERT_EQUAL_INT(0, scan.gateway);
        TEST_ASSERT_EQUAL_INT(1, peer.opens);
        TEST_ASSERT_EQUAL_INT(1, peer.closes);
        TEST_ASSERT_FALSE(peer.held);
    }
}

TEST(lighting_list_has_no_access_prompt_or_function_channel) {
    char *args[] = {"micu", "lighting", "counted", "list", "45"};
    reset();
    peer.replay = true;
    micu_command(5, args);
    TEST_ASSERT_EQUAL_INT(1, peer.opens);
    TEST_ASSERT_EQUAL_INT(1, peer.closes);
    args[3] = "unknown";
    micu_command(5, args);
    args[3] = "high";
    args[4] = "42";
    micu_command(5, args);
    TEST_ASSERT_EQUAL_INT(1, peer.opens);
}

TEST(lighting_rejects_stale_incomplete_or_expired_confirmation_before_open) {
    const char *lines[] = {"00000000 2 1\n", "00000001 2\n",
                           "00000001 2 2\n", "00000001 2 1 extra\n",
                           "\003",           ""};
    for (size_t i = 0; i < sizeof lines / sizeof lines[0]; ++i) {
        reset();
        peer.text = lines[i];
        micu_lighting_request_t q = {.family = MICU_COUNTED,
                                     .light = MICU_HIGH};
        micu_lighting_result_t out;
        TEST_ASSERT_EQUAL_INT(MICU_CANCELLED, micu_vif_lighting(q, &out));
        TEST_ASSERT_EQUAL_INT(0, peer.opens);
    }
}

static void check_lighting_output(char **args, const char *expected) {
    FILE *capture = tmpfile();
    TEST_ASSERT_NOT_NULL(capture);
    fflush(stdout);
    int saved = dup(STDOUT_FILENO);
    TEST_ASSERT_TRUE(saved >= 0);
    TEST_ASSERT_TRUE(dup2(fileno(capture), STDOUT_FILENO) >= 0);
    micu_command(4, args);
    fflush(stdout);
    int restored = dup2(saved, STDOUT_FILENO);
    close(saved);
    rewind(capture);
    char text[512];
    size_t n = fread(text, 1, sizeof text - 1, capture);
    text[n] = 0;
    fclose(capture);
    TEST_ASSERT_TRUE(restored >= 0);
    const char *dialog = strstr(text, "micu high waiting for off.");
    TEST_ASSERT_NOT_NULL(dialog);
    TEST_ASSERT_EQUAL_STRING(expected, dialog);
}

TEST(shell_lighting_uses_idle_maintenance_without_renewing_the_lamp) {
    static const char *const reports[] = {
        "13f target=13 start=acknowledged release=acknowledged channel=closed "
        "release_tx=sent",
        "10f target=10 start=acknowledged release=acknowledged channel=closed "
        "release_tx=sent",
        "10f target=10 start=uncertain release=skipped channel=lost "
        "release_tx=not-sent",
        "10f target=10 start=acknowledged release=acknowledged "
        "channel=cancelled release_tx=sent",
        "10f target=10 start=acknowledged release=uncertain channel=closed "
        "release_tx=sent",
    };
    for (size_t i = 0; i < sizeof reports / sizeof reports[0]; ++i) {
        reset();
        peer.text = "00000001 2 1\r\n";
        peer.lighting = peer.replay = true;
        peer.disconnect_in_dialog = i == 2;
        peer.cancel_dialog = i == 3;
        peer.repeat_stop = i == 4;
        char *args[] = {"micu", "lighting", i ? "counted" : "classic", "high"};
        char expected[256];
        snprintf(expected, sizeof expected,
                 "micu high waiting for off. Press Enter or type off and press "
                 "Enter.\nmicu action gateway=%s\n",
                 reports[i]);
        check_lighting_output(args, expected);
        TEST_ASSERT_EQUAL_INT(2, peer.opens);
        TEST_ASSERT_EQUAL_INT(2, peer.closes);
        TEST_ASSERT_EQUAL_INT(1, peer.starts);
        TEST_ASSERT_EQUAL_INT(i ? 2 : 1, peer.maintenance);
        TEST_ASSERT_EQUAL_INT(i != 2, peer.stops);
        TEST_ASSERT_FALSE(peer.held);
    }
}

TEST(whole_quiet_start_window_only_permits_one_guarded_cleanup) {
    reset();
    peer.text = "00000001 2 1\n";
    peer.lighting = peer.replay = peer.quiet_start = true;
    micu_lighting_request_t q = {.family = MICU_CLASSIC, .light = MICU_HIGH};
    micu_lighting_result_t out;
    TEST_ASSERT_EQUAL_INT(MICU_IO_ERROR, micu_vif_lighting(q, &out));
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_UNCERTAIN, out.start_state);
    TEST_ASSERT_EQUAL_INT(MICU_LIGHT_ACK, out.release_state);
    TEST_ASSERT_EQUAL_INT(MICU_SENT, out.release_tx);
    TEST_ASSERT_EQUAL_INT(1, peer.starts);
    TEST_ASSERT_EQUAL_INT(1, peer.stops);
    TEST_ASSERT_EQUAL_INT(0, peer.maintenance);
    TEST_ASSERT_FALSE(peer.held);
}

TEST(queued_stop_beats_a_due_keepalive) {
    for (int during = 0; during < 2; ++during) {
        reset();
        TEST_ASSERT_EQUAL_INT(MICU_OPENED,
                              open_channel(&channel, MICU_COUNTED));
        fake_clock_advance_ms(2001);
        peer.text = during ? NULL : "OFF\n";
        peer.stop_on_settle = during;
        micu_lighting_route_t route = {.name = "high", .target = 0x10};
        micu_frame_t frame = {0};
        TEST_ASSERT_EQUAL_INT(MICU_RX_WINDOW_END,
                              observe(&channel, &route, 0, 2000, &frame));
        TEST_ASSERT_EQUAL_INT(0, peer.maintenance);
        /* A stop already queued and one received during settle both
         * require exactly one clean boundary before release. */
        TEST_ASSERT_EQUAL_INT(1, peer.settled);
        TEST_ASSERT_EQUAL_INT(MICU_OK, close_channel(&channel));
    }
}

TEST(lighting_observes_delayed_finals_and_worker_faults_before_reporting) {
    for (int mode = 0; mode < 5; ++mode) {
        reset();
        peer.text = "00000001 2 1\n";
        peer.lighting = peer.replay = true;
        peer.repeat_start = mode == 0;
        peer.repeat_stop = mode == 1;
        peer.damaged_tail = mode == 2;
        peer.cancel_dialog = mode == 3;
        peer.maintenance_race = mode == 4;
        micu_lighting_request_t q = {.family = MICU_COUNTED,
                                     .light = MICU_HIGH};
        micu_lighting_result_t out;
        micu_status_t status = micu_vif_lighting(q, &out);
        TEST_ASSERT_EQUAL_INT(mode == 3 ? MICU_CANCELLED : MICU_IO_ERROR,
                              status);
        TEST_ASSERT_EQUAL_INT(1, peer.starts);
        TEST_ASSERT_EQUAL_INT(1, peer.stops);
        TEST_ASSERT_EQUAL_INT(mode == 4   ? 0
                              : mode == 0 ? 1
                                          : 2,
                              peer.maintenance);
        TEST_ASSERT_EQUAL_INT(mode == 4, out.keepalive_failed);
        TEST_ASSERT_EQUAL_INT(mode == 0 || mode == 4 ? MICU_LIGHT_UNCERTAIN
                                                     : MICU_LIGHT_ACK,
                              out.start_state);
        TEST_ASSERT_EQUAL_INT(mode == 1 || mode == 2 ? MICU_LIGHT_UNCERTAIN
                                                     : MICU_LIGHT_ACK,
                              out.release_state);
        TEST_ASSERT_EQUAL_INT(MICU_SENT, out.release_tx);
        TEST_ASSERT(esp_timer_get_time() - peer.released_at >= 1500000);
        TEST_ASSERT_FALSE(peer.held);
    }
}
