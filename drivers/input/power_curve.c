/*
 * SPDX-License-Identifier: MIT
 *
 * PowerCurve implementation. Every per-sample operation is integer; float
 * pow() runs only in power_curve_update(), which happens at init and after a
 * parameter change (a shell command, never per movement).
 */

#include "power_curve.h"

#include <math.h>

void power_curve_update(struct power_curve *c) {
    if (!c->dirty) {
        return;
    }

    double r = (double)c->rate / 256.0;
    double e = (double)c->exp / 256.0;
    double s = (double)c->start / 256.0;
    double sn = (double)c->sens / 256.0;
    double cap = (double)c->max / 256.0;

    /* exp 0 would make pow(0, 0) = 1; treat it as the identity exponent. */
    if (e <= 0.0) {
        e = 1.0;
    }

    for (uint16_t v = 0; v < POWER_CURVE_LUT_SIZE; v++) {
        double f = s + pow(r * (double)v, e);
        double val = sn * f;

        if (val > cap) {
            val = cap;
        }
        if (val > (double)POWER_CURVE_GAIN_MAX_Q8 / 256.0) {
            val = (double)POWER_CURVE_GAIN_MAX_Q8 / 256.0;
        }
        c->lut[v] = (uint16_t)(val * 256.0 + 0.5);
    }

    c->dirty = false;
}

void power_curve_init(struct power_curve *c, uint16_t sens, uint16_t rate, uint16_t exp,
                      uint16_t start, uint16_t max) {
    c->sens = sens;
    c->rate = rate;
    c->exp = exp;
    c->start = start;
    c->max = max;
    c->rem_x = 0;
    c->rem_y = 0;
    c->dirty = true;
    power_curve_update(c);
}

void power_curve_set(struct power_curve *c, uint16_t sens, uint16_t rate, uint16_t exp,
                     uint16_t start, uint16_t max) {
    c->sens = sens;
    c->rate = rate;
    c->exp = exp;
    c->start = start;
    c->max = max;
    c->dirty = true;
}

uint16_t power_curve_gain(struct power_curve *c, uint16_t v) {
    if (c->dirty) {
        power_curve_update(c);
    }
    if (v >= POWER_CURVE_LUT_SIZE) {
        v = POWER_CURVE_LUT_SIZE - 1;
    }
    return c->lut[v];
}

/* Digit-by-digit integer square root (floor), no libm at runtime. */
static uint16_t isqrt32(uint32_t n) {
    uint32_t res = 0;
    uint32_t bit = (uint32_t)1 << 30;

    while (bit > n) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res > UINT16_MAX ? UINT16_MAX : (uint16_t)res;
}

uint16_t power_curve_magnitude(int16_t x, int16_t y) {
    int32_t ax = x;
    int32_t ay = y;
    uint32_t mag2 = (uint32_t)(ax * ax) + (uint32_t)(ay * ay);

    return isqrt32(mag2);
}

void power_curve_apply(struct power_curve *c, int16_t x, int16_t y, uint16_t v, int16_t *out_x,
                       int16_t *out_y) {
    if (c->dirty) {
        power_curve_update(c);
    }

    if (x == 0 && y == 0) {
        *out_x = 0;
        *out_y = 0;
        c->rem_x = 0;
        c->rem_y = 0;
        return;
    }

    uint16_t g = power_curve_gain(c, v);

    int32_t tx = (int32_t)x * g + c->rem_x;
    int32_t ty = (int32_t)y * g + c->rem_y;

    /* Truncation toward zero keeps the remainder sign-consistent per axis. */
    int16_t sx = tx / 256;
    int16_t sy = ty / 256;
    c->rem_x = (int16_t)(tx - (int32_t)sx * 256);
    c->rem_y = (int16_t)(ty - (int32_t)sy * 256);

    if (sx > POWER_CURVE_OUT_MAX) {
        sx = POWER_CURVE_OUT_MAX;
    }
    if (sx < -POWER_CURVE_OUT_MAX) {
        sx = -POWER_CURVE_OUT_MAX;
    }
    if (sy > POWER_CURVE_OUT_MAX) {
        sy = POWER_CURVE_OUT_MAX;
    }
    if (sy < -POWER_CURVE_OUT_MAX) {
        sy = -POWER_CURVE_OUT_MAX;
    }

    *out_x = sx;
    *out_y = sy;
}
