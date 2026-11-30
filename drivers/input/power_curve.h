/*
 * SPDX-License-Identifier: MIT
 *
 * RawAccel-style "Power" pointer acceleration curve.
 *
 * Ported from zmk-ps2-trackpoint-driver's power_curve.c (Exp74, the on-device
 * PowerCurve) for the TPS43 trackpad:
 *
 *   f(v) = start + (rate * v)^exponent
 *   out  = (x, y) * sens * f(v)
 *
 * Every parameter is Q8.8, i.e. 256 == 1.0. `sens` is the master gain,
 * `start` is the gain at v = 0 (the slow-speed precision knob), `rate` and
 * `exponent` shape the knee. `rate = 0` collapses the curve to f(v) = start,
 * so the identity defaults (sens 256, rate 0, exponent 256, start 256) leave
 * the pointer stream untouched.
 *
 * The gain table is rebuilt with float pow() only when a parameter changes;
 * the per-sample path is integer (table lookup, fixed-point multiply,
 * fractional-remainder accumulation, int8 clamp).
 *
 * v is supplied by the caller. The trackpad feeds it a time-normalized speed
 * (pixels per 20 ms) so the curve shape does not move when the poll interval
 * or the BLE pacing changes.
 */

#ifndef ZMK_DRIVERS_INPUT_POWER_CURVE_H
#define ZMK_DRIVERS_INPUT_POWER_CURVE_H

#include <stdbool.h>
#include <stdint.h>

#define POWER_CURVE_LUT_SIZE 64
#define POWER_CURVE_OUT_MAX 127
/* Q8.8: max gain 8.0x, same ceiling as the Exp74 port. */
#define POWER_CURVE_GAIN_MAX_Q8 2048

struct power_curve {
	uint16_t sens; /* Q8.8 master gain                */
	uint16_t rate; /* Q8.8 curve shape (0 = off)      */
	uint16_t exp;  /* Q8.8 exponent (256 = linear)    */
	uint16_t start;/* Q8.8 gain at v = 0              */
	uint16_t max;  /* Q8.8 gain ceiling               */
	uint16_t lut[POWER_CURVE_LUT_SIZE];
	int16_t rem_x; /* fractional-remainder accumulator */
	int16_t rem_y;
	bool dirty;    /* LUT needs rebuild                */
};

/* Store the parameters and build the table. */
void power_curve_init(struct power_curve *c, uint16_t sens, uint16_t rate, uint16_t exp,
		      uint16_t start, uint16_t max);

/* Change the parameters; the table is rebuilt on the next apply. */
void power_curve_set(struct power_curve *c, uint16_t sens, uint16_t rate, uint16_t exp,
		     uint16_t start, uint16_t max);

/* Rebuild the table if a parameter changed (no-op when clean). */
void power_curve_update(struct power_curve *c);

/* Q8.8 gain for a speed bin (caller's units), clamped to the top bin. */
uint16_t power_curve_gain(struct power_curve *c, uint16_t v);

/* floor(sqrt(x*x + y*y)) for an input delta, clamped to UINT16_MAX. */
uint16_t power_curve_magnitude(int16_t x, int16_t y);

/* Apply the curve to one already-scaled delta at speed v. */
void power_curve_apply(struct power_curve *c, int16_t x, int16_t y, uint16_t v,
		       int16_t *out_x, int16_t *out_y);

#endif /* ZMK_DRIVERS_INPUT_POWER_CURVE_H */
