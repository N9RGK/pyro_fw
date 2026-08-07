/*
 * Pyro ground test, entered by jumper.
 *
 * Standard pre-flight ground test: performed outdoors on the fully assembled
 * rocket, with recovery gear packed and ejection charges installed, before it
 * goes on the pad.  Continuity is reported per channel, then each channel is
 * fired under a deliberate two-step handshake to confirm the charge separates
 * the airframe and deploys recovery.
 *
 * Deliberately written against hal.h alone — no platform headers — so the
 * routine ports with the HAL.  Delays are derived from hal_time_ms() rather
 * than a platform sleep, and every delay pumps hal_pyro_update() so a fired
 * channel always reaches its automatic safe timeout no matter where the
 * routine is waiting.
 *
 * SPDX-License-Identifier: MIT
 */
#include "pyro_test.h"
#include "hal.h"

/* Sequence timings (ms) */
#define PT_STARTUP_TONE_MS 1000
#define PT_STARTUP_PAUSE_MS 1000
#define PT_CONT_SETTLE_MS 1500
#define PT_DEBOUNCE_MS 50
#define PT_COUNTDOWN_STEPS 5
#define PT_COUNT_ON_MS 100
#define PT_COUNT_GAP_MS 900
#define PT_FIRE_TONE_MS 300
#define PT_FIRE_SAFE_MS 1000
#define PT_HEARTBEAT_ON_MS 50
#define PT_HEARTBEAT_GAP_MS 1950

/* ── Timing helpers ───────────────────────────────────────────────── */

/* Busy-wait that keeps the pyro timeout running.  hal_pyro_update() is a
 * no-op unless a channel is firing, so this is safe to call everywhere. */
static void pt_delay_ms(uint32_t ms) {
    uint32_t start = hal_time_ms();
    while ((hal_time_ms() - start) < ms)
        hal_pyro_update(hal_time_ms());
}

static void pt_buzz_long(uint32_t ms) {
    hal_buzzer_tone_on();
    pt_delay_ms(ms);
    hal_buzzer_tone_off();
}

static void pt_buzz_n(int n, uint32_t on_ms, uint32_t off_ms, uint32_t post_pause_ms) {
    for (int i = 0; i < n; i++) {
        hal_buzzer_tone_on();
        pt_delay_ms(on_ms);
        hal_buzzer_tone_off();
        if (off_ms)
            pt_delay_ms(off_ms);
    }
    if (post_pause_ms)
        pt_delay_ms(post_pause_ms);
}

/* ── Jumper sensing ───────────────────────────────────────────────── */

/* Two agreeing reads ~50 ms apart.
 * The buzzer must be idle for the reading to be meaningful — the sense pin
 * is shunted to the buzzer output — which hal_jumper_installed() enforces. */
static bool pt_stable_read(bool target) {
    if (hal_jumper_installed() != target)
        return false;
    pt_delay_ms(PT_DEBOUNCE_MS);
    return hal_jumper_installed() == target;
}

bool pyro_test_requested(void) {
    return pt_stable_read(true);
}

static void pt_wait_for_jumper(bool target) {
    for (;;) {
        pt_delay_ms(PT_DEBOUNCE_MS);
        if (pt_stable_read(target))
            return;
    }
}

/* ── Test sequence ────────────────────────────────────────────────── */

/* Report continuity audibly, using the conventional altimeter code:
 * 2 beeps = both good, 4 = channel 1 bad, 5 = channel 2 bad.
 * Both bad reports 4 then 5. */
static void pt_report_continuity(void) {
    hal_continuity_t c1, c2;
    hal_pyro_check(&c1, &c2);

    if (c1.good && c2.good) {
        hal_telemetry_send("$GT,CONT,OK,OK\r\n");
        pt_buzz_n(2, 150, 150, 800);
        return;
    }
    if (!c1.good) {
        hal_telemetry_send(c1.open ? "$GT,CONT,P1,OPEN\r\n" : "$GT,CONT,P1,SHORT\r\n");
        pt_buzz_n(4, 200, 200, 800);
    }
    if (!c2.good) {
        hal_telemetry_send(c2.open ? "$GT,CONT,P2,OPEN\r\n" : "$GT,CONT,P2,SHORT\r\n");
        pt_buzz_n(5, 200, 200, 800);
    }
}

/* One channel: remove the jumper to arm, re-fit it to fire, five-count,
 * fire, wait out the automatic safe timeout, then confirm. */
static void pt_test_channel(uint8_t channel) {
    hal_telemetry_send(channel == 1 ? "$GT,P1,REMOVE_JUMPER_TO_ARM\r\n" : "$GT,P2,REMOVE_JUMPER_TO_ARM\r\n");
    pt_wait_for_jumper(false);

    hal_telemetry_send(channel == 1 ? "$GT,P1,ARMED_REFIT_TO_FIRE\r\n" : "$GT,P2,ARMED_REFIT_TO_FIRE\r\n");
    pt_wait_for_jumper(true);

    hal_telemetry_send(channel == 1 ? "$GT,P1,COUNTDOWN\r\n" : "$GT,P2,COUNTDOWN\r\n");
    for (int i = PT_COUNTDOWN_STEPS; i > 0; i--)
        pt_buzz_n(1, PT_COUNT_ON_MS, 0, PT_COUNT_GAP_MS);

    hal_telemetry_send(channel == 1 ? "$GT,P1,FIRE\r\n" : "$GT,P2,FIRE\r\n");
    pt_buzz_long(PT_FIRE_TONE_MS);
    hal_pyro_fire(channel);

    /* hal_pyro_fire() is non-latching: hal_pyro_update() de-energises the
     * channel once its fixed fire duration elapses.  pt_delay_ms() pumps it,
     * and the guard below refuses to move on until the channel is safe. */
    pt_delay_ms(PT_FIRE_SAFE_MS);
    while (hal_pyro_is_firing())
        hal_pyro_update(hal_time_ms());

    hal_telemetry_send(channel == 1 ? "$GT,P1,SAFE\r\n" : "$GT,P2,SAFE\r\n");
    for (int i = 0; i < 3; i++)
        pt_buzz_n(2, 100, 100, 700);
}

void pyro_ground_test(void) {
    /* flight_init() normally owns this; it has not run and never will. */
    hal_pyro_init();
    hal_buzzer_init();

    hal_telemetry_send("$GT,MODE,JUMPER\r\n");
    pt_buzz_long(PT_STARTUP_TONE_MS);
    pt_delay_ms(PT_STARTUP_PAUSE_MS);

    pt_report_continuity();
    pt_delay_ms(PT_CONT_SETTLE_MS);

    pt_test_channel(1);
    pt_test_channel(2);

    hal_telemetry_send("$GT,DONE\r\n");
    for (;;)
        pt_buzz_n(1, PT_HEARTBEAT_ON_MS, 0, PT_HEARTBEAT_GAP_MS);
}
