/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 *
 * dabase_v2 dongle topology: event codes for the pad's absolute-position
 * channel.
 *
 * The west revision pinned by this branch ships a Zephyr input-event-codes.h
 * without the multitouch tracking id. ZMK ignores every INPUT_EV_ABS code
 * (its listener's handle_abs_code() is empty), so this channel is private to
 * the pad driver and the central's velocity processor; the numeric value only
 * has to match on both sides.
 */

#pragma once

#include <zephyr/dt-bindings/input/input-event-codes.h>

#ifndef INPUT_ABS_MT_TRACKING_ID
#define INPUT_ABS_MT_TRACKING_ID 0x39
#endif
