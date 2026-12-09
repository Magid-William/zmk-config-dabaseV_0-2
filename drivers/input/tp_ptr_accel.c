/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2: RawAccel-style pointer acceleration, on the dongle.
 *
 * The pad's REL deltas are scaled by a gain that depends on how fast the
 * finger is moving, so a slow drag stays precise and a flick covers ground.
 * The curve is the one Raw Accel calls "synchronous", ported as-is:
 *
 *   sens(v) = exp(+-tanh(ln(v/sync)^(gamma/ln(motivity)))^(0.5/smooth) * ln(motivity))
 *   gain(v) = (1/v) * integral(0..v) sens(v)      <- Raw Accel's "gain" switch
 *
 * Built once into a log2-spaced table (2^-3 .. 2^9 counts/ms, 8 points per
 * doubling, like Raw Accel's own table) and interpolated per report. Only
 * REL_X/REL_Y are touched, so the scroll layer (which turns X/Y into wheel
 * ticks before the base chain runs) and the volume layer are unaffected. The
 * edge-motion push is emitted as ordinary REL deltas and re-enters the
 * listener, so it is accelerated exactly like the pad's own movement.
 *
 * Speed is measured from the deltas themselves: they are accumulated per
 * report and divided by the elapsed time, then smoothed over avg-ms. The
 * output is integer HID counts, so the fractional part is carried per axis in
 * a remainder; a gain of 0.53 therefore still moves the cursor smoothly
 * instead of truncating every count to zero.
 *
 * Runtime knobs live in the `dabase_accel` shell command, and the dongle
 * console web app drives them from a browser.
 */

#define DT_DRV_COMPAT dabase_tp_pointer_accel

#include <math.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>

#include <zephyr/logging/log.h>
LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if IS_ENABLED(CONFIG_SHELL)
#include <zephyr/shell/shell.h>
#endif

/* Table geometry: log2(speed) from -3 to 9 counts/ms, 8 entries per doubling.
 * Below 0.125 c/ms the curve is flat anyway; above 512 c/ms the pad cannot go. */
#define ACC_LOG_START (-3)
#define ACC_LOG_STOP  9
#define ACC_PER_OCT   8
#define ACC_TABLE_LEN ((ACC_LOG_STOP - ACC_LOG_START) * ACC_PER_OCT + 1)

/* A gap longer than this between samples means the finger stopped or the
 * stream stalled: drop the accumulator instead of reading it as one huge
 * report. */
#define ACC_STALL_MS 100

/* Update the speed estimate at least this often, in case the split link ever
 * loses the report boundary flag. */
#define ACC_UPDATE_MS 8

#define ACC_GAIN_MAX 16.0f

struct accel_config {
    bool start_enabled;
    int32_t sensitivity;
    int32_t sync_milli;
    int32_t motivity_milli;
    int32_t gamma_milli;
    int32_t smooth_milli;
    int32_t cap_milli;
    int32_t avg_ms;
    int32_t counts_per_mm;
};

struct accel_data {
    const struct accel_config *config;

    bool enabled;
    bool have_speed;

    /* live copies, so the shell can move them without touching the config */
    float sens;
    float sync;
    float motivity;
    float gamma;
    float smooth;
    float cap;
    float avg_ms;
    int32_t counts_per_mm;

    /* speed estimate, counts/ms */
    float speed;
    float gain;
    int32_t gain_q16;

    /* report accumulator */
    int32_t acc_x;
    int32_t acc_y;
    int64_t last_update_ms;

    /* sub-count carry, per axis */
    int32_t rem_x;
    int32_t rem_y;

    float table[ACC_TABLE_LEN];
};

/* Raw Accel's LEGACY activation: the sensitivity curve the gain is derived
 * from. Kept in the same form as accel-synchronous.hpp so the numbers in a
 * Raw Accel profile keep their meaning here. */
static float acc_sens(const struct accel_data *d, float x) {
    float log_mot = logf(d->motivity);
    float gamma_const = d->gamma / log_mot;
    float sharpness = d->smooth > 0.0f ? 0.5f / d->smooth : 16.0f;
    float log_diff;

    if (x <= 0.0f) {
        return 1.0f / d->motivity;
    }

    log_diff = logf(x) - logf(d->sync);

    if (sharpness >= 16.0f) {
        /* Raw Accel switches to a linear clamp at the sharp end. */
        float log_space = gamma_const * log_diff;

        if (log_space < -1.0f) {
            return 1.0f / d->motivity;
        }
        if (log_space > 1.0f) {
            return d->motivity;
        }
        return expf(log_space * log_mot);
    }

    if (log_diff > 0.0f) {
        float e = powf(tanhf(powf(gamma_const * log_diff, sharpness)), 1.0f / sharpness);

        return expf(e * log_mot);
    }

    if (log_diff < 0.0f) {
        float e = -powf(tanhf(powf(-gamma_const * log_diff, sharpness)), 1.0f / sharpness);

        return expf(e * log_mot);
    }

    return 1.0f;
}

/* gain(v) = average of sens over [0, v]: Raw Accel's "gain switch" shape. */
static void acc_build_table(struct accel_data *d) {
    float prev_x = 0.0f;
    float prev_s = 1.0f / d->motivity;
    float integral = 0.0f;

    for (int i = 0; i < ACC_TABLE_LEN; i++) {
        float x = exp2f((float)ACC_LOG_START + (float)i / (float)ACC_PER_OCT);
        float s = acc_sens(d, x);

        integral += 0.5f * (prev_s + s) * (x - prev_x);
        d->table[i] = integral / x;
        prev_x = x;
        prev_s = s;
    }
}

static float acc_gain_at(const struct accel_data *d, float v) {
    float pos;
    int i;
    float f;

    if (v <= 0.0f) {
        return d->table[0];
    }

    pos = (log2f(v) - (float)ACC_LOG_START) * (float)ACC_PER_OCT;
    if (pos <= 0.0f) {
        return d->table[0];
    }
    if (pos >= (float)(ACC_TABLE_LEN - 1)) {
        return d->table[ACC_TABLE_LEN - 1];
    }

    i = (int)pos;
    f = pos - (float)i;
    return d->table[i] + (d->table[i + 1] - d->table[i]) * f;
}

/* Turn the curve into the fixed-point gain the events are scaled with. */
static void acc_update_gain(struct accel_data *d) {
    float g = d->have_speed ? acc_gain_at(d, d->speed) : 1.0f;

    g *= d->sens;

    /* Optional ceiling on the output speed, in counts/ms. */
    if (d->cap > 0.0f && d->speed > 0.0f) {
        float gmax = d->cap / d->speed;

        if (g > gmax) {
            g = gmax;
        }
    }

    if (g < 0.0f) {
        g = 0.0f;
    }
    if (g > ACC_GAIN_MAX) {
        g = ACC_GAIN_MAX;
    }

    d->gain = g;
    d->gain_q16 = (int32_t)(g * 65536.0f + 0.5f);
}

/* One sample: |delta| / dt, smoothed, then the gain for the next report. */
static void acc_sample(struct accel_data *d, int64_t now) {
    int64_t dt = now - d->last_update_ms;
    float mag;
    float v;
    float alpha;

    d->last_update_ms = now;

    if (dt <= 0) {
        return;
    }

    if (dt > ACC_STALL_MS) {
        d->acc_x = 0;
        d->acc_y = 0;
        d->speed = 0.0f;
        d->have_speed = false;
        acc_update_gain(d);
        return;
    }

    mag = sqrtf((float)d->acc_x * (float)d->acc_x + (float)d->acc_y * (float)d->acc_y);
    v = mag / (float)dt;

    alpha = (float)dt / ((float)dt + d->avg_ms);
    if (alpha > 1.0f) {
        alpha = 1.0f;
    }

    if (!d->have_speed) {
        d->speed = v;
        d->have_speed = true;
    } else {
        d->speed += (v - d->speed) * alpha;
    }

    d->acc_x = 0;
    d->acc_y = 0;

    acc_update_gain(d);
}

/* Integer output with the fraction carried, so sub-count gain survives. */
static int32_t acc_scale(struct accel_data *d, int32_t value, int32_t *rem) {
    int64_t total = (int64_t)value * d->gain_q16 + *rem;
    int32_t out = (int32_t)(total >> 16);

    *rem = (int32_t)(total - ((int64_t)out << 16));
    return out;
}

static void acc_reset_state(struct accel_data *d) {
    d->acc_x = 0;
    d->acc_y = 0;
    d->speed = 0.0f;
    d->have_speed = false;
    d->rem_x = 0;
    d->rem_y = 0;
    d->last_update_ms = k_uptime_get();
    acc_update_gain(d);
}

static int acc_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                            uint32_t param2, struct zmk_input_processor_state *state) {
    struct accel_data *d = dev->data;
    int32_t *rem;
    int64_t now;

    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (!d->enabled || event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    switch (event->code) {
    case INPUT_REL_X:
        rem = &d->rem_x;
        d->acc_x += event->value;
        break;
    case INPUT_REL_Y:
        rem = &d->rem_y;
        d->acc_y += event->value;
        break;
    default:
        /* Wheel, horizontal wheel, anything else: not a pointer axis. */
        return ZMK_INPUT_PROC_CONTINUE;
    }

    event->value = acc_scale(d, event->value, rem);

    now = k_uptime_get();
    if (event->sync || (now - d->last_update_ms) >= ACC_UPDATE_MS) {
        acc_sample(d, now);
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static int acc_init(const struct device *dev) {
    struct accel_data *d = dev->data;
    const struct accel_config *c = dev->config;

    d->enabled = c->start_enabled;

    d->sens = (float)c->sensitivity / 100.0f;
    d->sync = (float)c->sync_milli / 1000.0f;
    d->motivity = (float)c->motivity_milli / 1000.0f;
    d->gamma = (float)c->gamma_milli / 1000.0f;
    d->smooth = (float)c->smooth_milli / 1000.0f;
    d->cap = (float)c->cap_milli / 1000.0f;
    d->avg_ms = (float)c->avg_ms;
    d->counts_per_mm = c->counts_per_mm > 0 ? c->counts_per_mm : 46;

    /* Guard the maths: a motivity of 1 divides by ln(1), a sync speed of 0
     * has no logarithm. */
    if (d->motivity < 1.01f) {
        d->motivity = 1.01f;
    }
    if (d->sync < 0.01f) {
        d->sync = 0.01f;
    }
    if (d->gamma < 0.01f) {
        d->gamma = 0.01f;
    }
    if (d->avg_ms < 0.0f) {
        d->avg_ms = 0.0f;
    }

    acc_build_table(d);
    acc_reset_state(d);

    return 0;
}

static struct zmk_input_processor_driver_api acc_api = {
    .handle_event = acc_handle_event,
};

#if IS_ENABLED(CONFIG_SHELL)
static struct accel_data *acc_shell_data(void) {
    const struct device *dev = DEVICE_DT_INST_GET(0);

    if (!device_is_ready(dev)) {
        return NULL;
    }
    return dev->data;
}

/* milli-units to "d.ddd" without pulling float formatting into the shell. */
static void acc_print_milli(const struct shell *sh, const char *label, float value) {
    int32_t milli = (int32_t)(value * 1000.0f + (value < 0.0f ? -0.5f : 0.5f));

    shell_fprintf(sh, SHELL_NORMAL, "%s:%d.%03d", label, (int)(milli / 1000), abs((int)(milli % 1000)));
}

static int acc_shell_status(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();
    int32_t speed_milli;
    int32_t mm_milli;

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (d == NULL) {
        return -ENODEV;
    }

    speed_milli = (int32_t)(d->speed * 1000.0f + 0.5f);
    mm_milli = (int32_t)((int64_t)speed_milli * 1000 / d->counts_per_mm);

    shell_print(sh, "accel: %s  sens:%d%%  avg:%d ms", d->enabled ? "on" : "off",
                (int)(d->sens * 100.0f + 0.5f), (int)(d->avg_ms + 0.5f));

    shell_fprintf(sh, SHELL_NORMAL, "  curve:");
    acc_print_milli(sh, " sync", d->sync);
    acc_print_milli(sh, " motivity", d->motivity);
    acc_print_milli(sh, " gamma", d->gamma);
    acc_print_milli(sh, " smooth", d->smooth);
    if (d->cap > 0.0f) {
        acc_print_milli(sh, " cap", d->cap);
    } else {
        shell_fprintf(sh, SHELL_NORMAL, " cap:off");
    }
    shell_fprintf(sh, SHELL_NORMAL, "\n");

    shell_fprintf(sh, SHELL_NORMAL, "  speed:%d.%03d c/ms (%d.%d mm/s)",
                  (int)(speed_milli / 1000), abs((int)(speed_milli % 1000)),
                  (int)(mm_milli / 1000), abs((int)((mm_milli % 1000) / 100)));
    acc_print_milli(sh, " gain", d->gain);
    shell_fprintf(sh, SHELL_NORMAL, "  rem:%ld,%ld\n", (long)d->rem_x, (long)d->rem_y);

    return 0;
}

static void acc_rebuild(struct accel_data *d) {
    acc_build_table(d);
    acc_update_gain(d);
}

static bool acc_read_milli(const struct shell *sh, const char *arg, const char *name, float lo,
                           float hi, int32_t *milli) {
    char *end = NULL;
    float v = strtof(arg, &end);

    if (end == arg || !isfinite(v)) {
        shell_error(sh, "%s: not a number: %s", name, arg);
        return false;
    }
    if (v < lo || v > hi) {
        int32_t lo_m = (int32_t)(lo * 1000.0f + 0.5f);
        int32_t hi_m = (int32_t)(hi * 1000.0f + 0.5f);

        shell_error(sh, "%s must be %d.%03d..%d.%03d", name, (int)(lo_m / 1000),
                    abs((int)(lo_m % 1000)), (int)(hi_m / 1000), abs((int)(hi_m % 1000)));
        return false;
    }

    *milli = (int32_t)(v * 1000.0f + (v < 0.0f ? -0.5f : 0.5f));
    return true;
}

static int acc_set_field(const struct shell *sh, struct accel_data *d, float *field,
                         const char *name, float lo, float hi, const char *arg, bool rebuild) {
    int32_t milli;

    if (!acc_read_milli(sh, arg, name, lo, hi, &milli)) {
        return -EINVAL;
    }

    *field = (float)milli / 1000.0f;
    if (rebuild) {
        acc_rebuild(d);
    }

    shell_fprintf(sh, SHELL_NORMAL, "%s:%d.%03d\n", name, (int)(milli / 1000), abs((int)(milli % 1000)));
    return 0;
}

static int acc_shell_on(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (d == NULL) {
        return -ENODEV;
    }

    d->enabled = true;
    acc_reset_state(d);
    shell_print(sh, "accel: on");
    return 0;
}

static int acc_shell_off(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (d == NULL) {
        return -ENODEV;
    }

    d->enabled = false;
    shell_print(sh, "accel: off");
    return 0;
}

static int acc_shell_sync(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    return acc_set_field(sh, d, &d->sync, "sync", 0.01f, 500.0f, argv[1], true);
}

static int acc_shell_motivity(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    return acc_set_field(sh, d, &d->motivity, "motivity", 1.01f, 10.0f, argv[1], true);
}

static int acc_shell_gamma(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    return acc_set_field(sh, d, &d->gamma, "gamma", 0.05f, 10.0f, argv[1], true);
}

static int acc_shell_smooth(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }
    return acc_set_field(sh, d, &d->smooth, "smooth", 0.0f, 10.0f, argv[1], true);
}

static int acc_shell_sens(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();
    int32_t pct;

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }

    pct = (int32_t)strtol(argv[1], NULL, 10);
    if (pct < 10 || pct > 400) {
        shell_error(sh, "sens must be 10..400 percent");
        return -EINVAL;
    }

    d->sens = (float)pct / 100.0f;
    acc_update_gain(d);
    shell_print(sh, "sens: %d%%", (int)pct);
    return 0;
}

static int acc_shell_cap(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();
    int32_t milli;

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }

    if (strcmp(argv[1], "off") == 0) {
        d->cap = 0.0f;
        acc_update_gain(d);
        shell_print(sh, "cap: off");
        return 0;
    }

    if (!acc_read_milli(sh, argv[1], "cap", 0.0f, 200.0f, &milli)) {
        return -EINVAL;
    }

    d->cap = (float)milli / 1000.0f;
    acc_update_gain(d);
    shell_fprintf(sh, SHELL_NORMAL, "cap:%d.%03d c/ms\n", (int)(milli / 1000), abs((int)(milli % 1000)));
    return 0;
}

static int acc_shell_avg(const struct shell *sh, size_t argc, char **argv) {
    struct accel_data *d = acc_shell_data();
    int32_t ms;

    ARG_UNUSED(argc);

    if (d == NULL) {
        return -ENODEV;
    }

    ms = (int32_t)strtol(argv[1], NULL, 10);
    if (ms < 0 || ms > 500) {
        shell_error(sh, "avg must be 0..500 ms");
        return -EINVAL;
    }

    d->avg_ms = (float)ms;
    shell_print(sh, "avg: %d ms", (int)ms);
    return 0;
}

static int acc_shell_reset(const struct shell *sh, size_t argc, char **argv) {
    const struct device *dev = DEVICE_DT_INST_GET(0);

    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (!device_is_ready(dev)) {
        return -ENODEV;
    }

    acc_init(dev);
    shell_print(sh, "accel: back to the devicetree defaults");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
    acc_sub,
    SHELL_CMD(status, NULL, "Show the curve and the live speed estimate", acc_shell_status),
    SHELL_CMD(on, NULL, "Enable acceleration", acc_shell_on),
    SHELL_CMD(off, NULL, "Disable acceleration", acc_shell_off),
    SHELL_CMD_ARG(sync, NULL, "<counts/ms> synchronous speed", acc_shell_sync, 2, 0),
    SHELL_CMD_ARG(motivity, NULL, "<ratio> 1.01..10", acc_shell_motivity, 2, 0),
    SHELL_CMD_ARG(gamma, NULL, "<exponent> 0.05..10", acc_shell_gamma, 2, 0),
    SHELL_CMD_ARG(smooth, NULL, "<0..10>", acc_shell_smooth, 2, 0),
    SHELL_CMD_ARG(sens, NULL, "<percent> 10..400", acc_shell_sens, 2, 0),
    SHELL_CMD_ARG(cap, NULL, "<counts/ms|off> output speed ceiling", acc_shell_cap, 2, 0),
    SHELL_CMD_ARG(avg, NULL, "<ms> speed averaging", acc_shell_avg, 2, 0),
    SHELL_CMD(reset, NULL, "Back to the devicetree defaults", acc_shell_reset),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(dabase_accel, &acc_sub, "TPS43 pointer acceleration (RawAccel-style)", NULL);
#endif

#define ACC_INST(n)                                                                                \
    static const struct accel_config acc_config_##n = {                                            \
        .start_enabled = DT_INST_PROP(n, start_enabled),                                           \
        .sensitivity = DT_INST_PROP(n, sensitivity),                                               \
        .sync_milli = DT_INST_PROP(n, sync_speed_milli),                                           \
        .motivity_milli = DT_INST_PROP(n, motivity_milli),                                         \
        .gamma_milli = DT_INST_PROP(n, gamma_milli),                                               \
        .smooth_milli = DT_INST_PROP(n, smooth_milli),                                             \
        .cap_milli = DT_INST_PROP(n, cap_milli),                                                   \
        .avg_ms = DT_INST_PROP(n, avg_ms),                                                         \
        .counts_per_mm = DT_INST_PROP(n, counts_per_mm),                                           \
    };                                                                                             \
    static struct accel_data acc_data_##n = {.config = &acc_config_##n};                           \
    DEVICE_DT_INST_DEFINE(n, acc_init, NULL, &acc_data_##n, &acc_config_##n, POST_KERNEL,          \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &acc_api);

DT_INST_FOREACH_STATUS_OKAY(ACC_INST)
