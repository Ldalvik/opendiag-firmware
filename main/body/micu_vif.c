/* SPDX-License-Identifier: GPL-3.0-only */
#include "micu_vif.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "kline_codec.h"
#include "micu_internal.h"
#include "usb_cdc.h"
#include "vif.h"

#define OWNER VIF_OWNER_SHELL
#define BUS VIF_BUS_KLINE

typedef struct {
    bool claimed, counted, cancelled, reading, testing, starting,
        keepalive_failed;
    uint32_t sequence, tx_end_us, last_poll_us, rx_us;
    uint32_t console;
    bus_stats_t baseline;
} channel_t;

/* Also called by the UART worker. Only read nonblocking guard state here. */
static bool console_current(uint32_t generation) {
    return !vif_shell_abort_pending() &&
           usb_cdc_get_line_status(USB_CDC_INTERFACE_SHELL) &&
           generation == usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL);
}

static bool active(channel_t *c) {
    if (c->cancelled)
        return false;
    if (c->testing)
        return console_current(c->console);
    /* The nonblocking console latches EOF on an idle read. */
    int ch = getchar();
    if (ch == EOF)
        clearerr(stdin);
    c->cancelled = ch == 3 || !console_current(c->console);
    return !c->cancelled;
}

static bool healthy(channel_t *c, bus_stats_t *now) {
    const bus_stats_t *b = &c->baseline;
    return c->claimed && active(c) && vif_bus_is_open(OWNER, BUS) &&
           !vif_bus_stats(BUS, now) && now->rx_io_errors == b->rx_io_errors &&
           now->rx_bad_checksum == b->rx_bad_checksum &&
           now->rx_short == b->rx_short && now->rx_too_long == b->rx_too_long &&
           now->rx_dropped == b->rx_dropped &&
           now->rx_overrun == b->rx_overrun && now->rx_break == b->rx_break &&
           now->rx_frame_err == b->rx_frame_err &&
           now->tx_echo_bad == b->tx_echo_bad &&
           now->tx_echo_missing == b->tx_echo_missing;
}

/* Account for every received byte between writes, including fragments
 * that have not formed a queue entry yet. */
static bool idle(channel_t *c) {
    bus_stats_t now;
    bus_msg_t msg;
    uint8_t byte;
    bus_msg_init(&msg, &byte, 1);
    return healthy(c, &now) && now.rx_bytes == c->baseline.rx_bytes &&
           vif_bus_recv(OWNER, BUS, &msg, 0) == BUS_ERR_TIMEOUT;
}

static bool release(channel_t *c) {
    if (c->claimed && vif_bus_close(OWNER, BUS) != ESP_OK)
        return false;
    c->claimed = false;
    return true;
}

/* A quiet shell queue can still hide a partial message on the worker. */
static bool settled(channel_t *c) {
    return idle(c) &&
           !vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_KLINE_SETTLE, &c->sequence,
                          NULL) &&
           idle(c);
}

static micu_status_t close_channel(void *ctx) {
    channel_t *c = ctx;
    bool clean = settled(c);
    if (!release(c))
        return MICU_CLOSE_FAILED;
    if (!active(c))
        return MICU_CANCELLED;
    return clean ? MICU_OK : MICU_IO_ERROR;
}

static bool configure(bus_param_t key, uint32_t value) {
    uint32_t actual;
    return !vif_bus_param_set(OWNER, BUS, key, value) &&
           !vif_bus_param_get(OWNER, BUS, key, &actual) && value == actual;
}

/* W and wake-pulse parameters are milliseconds. P3/P4 are half-ms ticks.
 * Read back the requested values before allowing the first pulse. */
static bool configure_wake(void) {
    static const struct {
        bus_param_t key;
        uint16_t ms;
    } timing[] = {
        {BUS_P_TIDLE, 300},  {BUS_P_TINIL, 25},   {BUS_P_TWUP, 50},
        {BUS_P_W0_MIN, 300}, {BUS_P_W1_MAX, 300}, {BUS_P_W2_MAX, 20},
        {BUS_P_W3_MAX, 20},  {BUS_P_W4_MAX, 50},  {BUS_P_W5_MIN, 300},
    };
    for (size_t i = 0; i < sizeof timing / sizeof timing[0]; ++i)
        if (!configure(timing[i].key, timing[i].ms))
            return false;
    return true;
}

static micu_open_t open_channel(void *ctx, micu_family_t family) {
    channel_t *c = ctx;
    if (c->claimed || !active(c) || vif_bus_current(OWNER, BUS) != VIF_BUS_NONE)
        return MICU_OPEN_ERROR;
    *c = (channel_t){.counted = family == MICU_COUNTED, .console = c->console};
    esp_err_t rc = vif_bus_open(OWNER, BUS, NULL);
    c->claimed = vif_bus_current(OWNER, BUS) == BUS;
    /* Pin 15 must be available for the mirrored K+L wake. Keep the
     * driver's fresh 8N1, checksum and zero retransmission defaults. */
    if (rc != ESP_OK || !c->claimed || vif_bus_stats(BUS, &c->baseline) ||
        !configure(BUS_P_K_LINE_ONLY, 0) ||
        !configure(BUS_P_DATA_RATE, 10400) ||
        !configure(BUS_P_KLINE_FRAME_MODE, BUS_KLINE_FRAME_ISO14230) ||
        !configure(BUS_P_P3_MIN, c->counted ? 0 : 110) ||
        !configure(BUS_P_P4_MIN, c->counted ? 0 : 10) || !configure_wake() ||
        !idle(c)) {
        release(c);
        return MICU_OPEN_ERROR;
    }
    return MICU_OPENED;
}

static bool initialize(channel_t *c, bus_ioctl_t op, bus_init_t *init) {
    /* A KWP key pair on a five-baud wake must not add a generic F1
     * StopCommunication to a body session that uses tester F0. */
    init->micu_wake = true;
    init->micu_current = console_current;
    init->micu_generation = c->console;
    init->micu_sequence = c->sequence;
    if (!idle(c) || vif_bus_ioctl(OWNER, BUS, op, init, init))
        return false;
    /* The wake waveform itself can be seen by the UART as a break or
     * framing error. Carry all other counters across the ioctl. */
    bus_stats_t now;
    if (vif_bus_stats(BUS, &now))
        return false;
    c->baseline.rx_break = now.rx_break;
    c->baseline.rx_frame_err = now.rx_frame_err;
    return healthy(c, &now);
}

static micu_tx_t five_baud(void *ctx, uint8_t address, uint8_t keys[2]) {
    channel_t *c = ctx;
    bus_link_t link;
    bus_stats_t now;
    bus_init_t init = {.address = address};
    /* Check the current handshake even if an earlier session recorded a
     * missing inverse address in the cumulative driver statistics. */
    if (address != 0x46 || !idle(c) ||
        !configure(BUS_P_FIVE_BAUD_MOD, BUS_FIVE_BAUD_STD_INIT) ||
        !configure(BUS_P_W5_MIN, c->counted ? 300 : 700) ||
        !configure(BUS_P_W4_MIN, c->counted ? 50 : 25) ||
        !initialize(c, BUS_IOCTL_FIVE_BAUD_INIT, &init) ||
        vif_bus_ioctl(OWNER, BUS, BUS_IOCTL_GET_LINK, NULL, &link) ||
        !healthy(c, &now) || now.init_no_addr != c->baseline.init_no_addr ||
        !link.connected || link.address != address || link.baud < 10192 ||
        link.baud > 10608 || link.w1_us > 300000 || link.w2_us > 20000 ||
        link.w3_us > 20000 || link.w4_us > 50000 ||
        (init.key[0] != 0x8f && init.key[1] != 0x8f) ||
        memcmp(link.key, init.key, 2) || !idle(c))
        return MICU_TX_ERROR;
    memcpy(keys, init.key, 2);
    return MICU_SENT;
}

static micu_tx_t fast_wake(channel_t *c, const uint8_t *bytes, size_t len) {
    bus_init_t init = {.address = 0x46,
                       .msg_len = len,
                       .raw_response = true,
                       .no_response = true,
                       .tx_flags = BUS_TX_NO_CHECKSUM};
    if (len > sizeof init.msg)
        return MICU_TX_ERROR;
    memcpy(init.msg, bytes, len);
    if (!initialize(c, BUS_IOCTL_FAST_INIT, &init))
        return MICU_TX_ERROR;
    c->tx_end_us = init.tx_end_us;
    return MICU_SENT;
}

static micu_tx_t send_frame(void *ctx, bool fast, const uint8_t *bytes,
                            size_t len) {
    channel_t *c = ctx;
    c->starting = false;
    c->reading = false;
    c->last_poll_us = 0;
    if (fast)
        return fast_wake(c, bytes, len);
    bus_msg_t msg;
    bus_msg_tx(&msg, bytes, len, 0);
    uint32_t flags = BUS_TX_CHECK_RX | BUS_TX_NO_CHECKSUM;
    if (!idle(c) || vif_bus_submit(OWNER, BUS, &msg, flags, c->sequence))
        return MICU_NOT_SENT;
    bus_tx_result_t tx;
    if (vif_bus_tx_wait(OWNER, BUS) || !vif_bus_tx_poll(OWNER, BUS, &tx) ||
        !tx.complete)
        return MICU_TX_ERROR;
    if (!tx.started)
        return MICU_NOT_SENT;
    if (!tx.ended || tx.status)
        return MICU_TX_ERROR;
    c->tx_end_us = tx.ended_us;
    size_t header = (bytes[0] & 63) ? 3 : 4;
    c->starting = len == header + 9 && bytes[header] == 0x30;
    c->reading = len == header + 4 && bytes[header] == 0x21;
    return MICU_SENT;
}

static bool settled_empty(channel_t *c, uint32_t deadline_us) {
    /* Only an unanswered classic read can earn a retry. Check the same
     * receive epoch on the UART worker after the entire window elapsed. */
    return c->reading && !c->counted &&
           deadline_us == MICU_CLASSIC_READ_MS * 1000u && settled(c);
}

static micu_rx_t receive_frame(void *ctx, uint32_t deadline_us,
                               micu_frame_t *frame) {
    channel_t *c = ctx;
    bus_msg_t msg;
    bus_msg_init(&msg, frame->bytes, sizeof frame->bytes);
    while (active(c) && vif_bus_is_open(OWNER, BUS)) {
        uint32_t elapsed = (uint32_t)esp_timer_get_time() - c->tx_end_us;
        /* An empty counted read poll already charged to expiry cannot
         * be revived by another delivery on a subsequent pass. */
        bool counted_read = c->counted && c->reading;
        if (counted_read && c->last_poll_us >= deadline_us)
            return MICU_RX_ERROR;
        /* Poll before expiry. A timely final may be queued behind a
         * pending response while the shell is descheduled. */
        bool expired = elapsed >= deadline_us;
        int n = vif_bus_recv(OWNER, BUS, &msg, expired ? 0 : 1);
        frame->previous_poll_us = c->last_poll_us;
        c->last_poll_us = (uint32_t)esp_timer_get_time() - c->tx_end_us;
        if (n == BUS_ERR_TIMEOUT) {
            if (!expired)
                continue;
            frame->elapsed_us = elapsed;
            if (c->starting && settled(c))
                return MICU_RX_ACTION_TIMEOUT;
            return settled_empty(c, deadline_us) ? MICU_RX_SETTLED_EMPTY
                                                 : MICU_RX_ERROR;
        }
        bus_stats_t now;
        uint32_t age = msg.timestamp_us - c->tx_end_us;
        if (n <= 0 || n != msg.len || msg.status ||
            msg.sequence != c->sequence + 1 || !healthy(c, &now) ||
            (!counted_read && age >= deadline_us) || age > c->last_poll_us)
            return MICU_RX_ERROR;
        c->baseline.rx_bytes += msg.len;
        c->sequence = msg.sequence;
        c->rx_us = msg.timestamp_us;
        frame->len = msg.len;
        frame->elapsed_us = age;
        return MICU_RX_FRAME;
    }
    return MICU_RX_ERROR;
}

static micu_io_t operations(channel_t *channel) {
    channel->console = usb_cdc_line_generation(USB_CDC_INTERFACE_SHELL);
    return (micu_io_t){.ctx = channel,
                       .open = open_channel,
                       .close = close_channel,
                       .send = send_frame,
                       .receive = receive_frame,
                       .five_baud = five_baud};
}

static micu_status_t finish(channel_t *channel, micu_status_t result) {
    /* Even a failed open or close can leave a retained VIF claim. */
    if (!release(channel) || result == MICU_CLOSE_FAILED)
        return MICU_CLOSE_FAILED;
    return channel->cancelled ? MICU_CANCELLED : result;
}

static micu_status_t scan(micu_family_t family, uint8_t link_count,
                          const micu_classic_profile_t *profile,
                          micu_result_t *out) {
    channel_t channel = {0};
    const micu_io_t io = operations(&channel);
    micu_status_t result = profile
                               ? micu_discover_classic(profile, &io, out)
                               : micu_discover(family, link_count, &io, out);
    return finish(&channel, result);
}

micu_status_t micu_vif_discover(micu_family_t family, uint8_t link_count,
                                micu_result_t *out) {
    return scan(family, link_count, NULL, out);
}

micu_status_t micu_vif_discover_classic(const micu_classic_profile_t *profile,
                                        micu_result_t *out) {
    return scan(MICU_CLASSIC, 0, profile, out);
}

/* Keep console input in one place while the dialog owns it. The queued
 * stop line wins over maintenance, including at the idle boundary. */
static micu_status_t testing(void *ctx, const micu_lighting_route_t *route,
                             uint32_t idle_ms) {
    channel_t *c = ctx;
    char line[4];
    bool ready = false;
    size_t used = 0;
    uint8_t frame[] = {0x80, route->target, 0xf0, 2, 0x3e, 2, 0};
    frame[6] = kline_checksum(frame, 6);
    uint32_t last = c->counted ? c->rx_us : c->tx_end_us;
    c->testing = true;
    printf(
        "micu %s waiting for off. Press Enter or type off and press Enter.\n",
        route->name);
    fflush(stdout);
    micu_status_t status = MICU_CANCELLED;
    while (console_current(c->console) && vif_bus_is_open(OWNER, BUS)) {
        int ch = getchar();
        if (ch == EOF) {
            clearerr(stdin);
            if (!idle(c)) {
                status = MICU_IO_ERROR;
                break;
            }
            if (idle_ms &&
                (uint32_t)esp_timer_get_time() - last >= idle_ms * 1000u) {
                /* A stop can arrive while the worker settles. Poll input
                 * once more before committing the maintenance write. */
                if (!ready && settled(c)) {
                    ready = true;
                    continue;
                }
                if (!ready ||
                    send_frame(c, false, frame, sizeof frame) != MICU_SENT) {
                    c->keepalive_failed = true;
                    status = MICU_IO_ERROR;
                    break;
                }
                last = c->tx_end_us;
                ready = false;
            }
            vTaskDelay(1);
        } else if (ch == 3 || ch == '\r' || ch == '\n') {
            if (used < sizeof line)
                line[used] = 0;
            if (ch == 3 || !used ||
                (used == 3 && (!strcmp(line, "off") || !strcmp(line, "OFF")))) {
                status = MICU_OK;
                break;
            }
            used = 0;
        } else if (ch == '\b' || ch == 127) {
            if (used && used < sizeof line)
                --used;
        } else if (used < sizeof line) {
            line[used++] = ch;
        }
    }
    c->testing = false;
    return status;
}

/* The token correlates a trusted operator's response with this invocation.
 * It is not a credential. Do not echo or persist the access line. */
static bool confirm(channel_t *c, micu_lighting_request_t *q) {
    char token[9], line[12];
    size_t used = 0;
    snprintf(token, sizeof token, "%08lx",
             (unsigned long)(uint32_t)esp_timer_get_time());
    printf("Confirm USA body KWP access (hidden): %s LEVEL VALIDATED\n", token);
    fflush(stdout);
    int64_t end = esp_timer_get_time() + 30000000;
    while (console_current(c->console) && esp_timer_get_time() < end) {
        int ch = getchar();
        if (ch == EOF) {
            clearerr(stdin);
            vTaskDelay(1);
        } else if (ch == '\r' || ch == '\n') {
            if (!used)
                continue;
            if (used != sizeof line || memcmp(line, token, 8) ||
                line[8] != ' ' || line[9] < '0' || line[9] > '9' ||
                line[10] != ' ' || (line[11] != '0' && line[11] != '1'))
                return false;
            q->level = line[9] - '0';
            q->validated = line[11] == '1';
            return true;
        } else if (ch == 3) {
            return false;
        } else if (used >= sizeof line || ch < 32 || ch > 126) {
            /* Discard the entire invalid line. A suffix is never a new
             * shell command. */
            used = sizeof line + 1;
        } else {
            line[used++] = ch;
        }
    }
    return false;
}

micu_status_t micu_vif_lighting(micu_lighting_request_t request,
                                micu_lighting_result_t *out) {
    if (!out)
        return MICU_INVALID;
    channel_t channel = {0};
    const micu_io_t io = operations(&channel);
    if (!confirm(&channel, &request)) {
        *out = (micu_lighting_result_t){.outcome = "access_unconfirmed",
                                        .release = "not_reached",
                                        .release_tx = MICU_NOT_SENT};
        return MICU_CANCELLED;
    }
    micu_status_t status = micu_lighting_run(&request, &io, testing, out);
    out->lost = !console_current(channel.console);
    out->keepalive_failed = channel.keepalive_failed;
    return finish(&channel, status);
}
