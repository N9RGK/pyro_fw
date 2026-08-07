/*
 * Pyro ground test, entered by jumper.
 *
 * A shunt across the buzzer pin and the jumper sense pin, present at
 * power-up, drops the board into a hands-on pyro ground test instead of
 * the flight state machine.  Performed outdoors on the fully assembled rocket
 * before it goes on the pad, to confirm the ejection charges separate the
 * airframe and deploy recovery.
 *
 * This coexists with the serial ground test (DD-011); it does not replace it.
 * The serial test remains available in PAD_IDLE when no jumper is fitted.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef PYRO_TEST_H
#define PYRO_TEST_H

#include <stdbool.h>

/* True if the test jumper is fitted, sampled with debounce.
 * Call from main() at boot, before flight_init().
 * Two agreeing reads ~50 ms apart are required, so a transient does not
 * divert the board into test mode. */
bool pyro_test_requested(void);

/* Run the hands-on pyro ground test.  NEVER RETURNS — the routine ends in
 * a heartbeat loop until power is removed.
 *
 * Blocking by design: it must run before flight_init() and before the async
 * task runner starts, so it owns the buzzer and pyro hardware outright and
 * cannot interact with the flight state machine.
 *
 * WARNING: this mode fires live pyro channels.  Each channel requires a
 * deliberate two-step handshake (remove the jumper to arm, re-fit it to
 * fire) followed by an audible five-count before the channel is energised. */
void pyro_ground_test(void);

#endif
