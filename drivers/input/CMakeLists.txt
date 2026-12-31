zephyr_library_amend()

zephyr_library_sources_ifdef(CONFIG_INPUT_TPS43 tps43.c)
target_sources_ifdef(CONFIG_INPUT_TPS43 app PRIVATE tps43_idle_sleeper.c)
target_sources_ifdef(CONFIG_INPUT_TPS43_TRACKPOINT app PRIVATE tps43_layer_gate.c)
target_sources_ifdef(CONFIG_INPUT_TPS43_POWER_POLICY app PRIVATE tps43_power_policy.c)
# dabase_v2: split-central keepalive that holds the pad's rail through gaming.
target_sources_ifdef(CONFIG_DABASE_TP_KEEPALIVE app PRIVATE tps43_keepalive.c)
# dabase_v2: central-side velocity processor. Compiled into the app target so
# it can see ZMK's include directory (drivers/input_processor.h, zmk/keymap.h).
target_sources_ifdef(CONFIG_DABASE_TP_ABS_POINTER app PRIVATE tp_abs_pointer.c)
# dabase_v2: central-side edge-motion processor, same app-target reason.
target_sources_ifdef(CONFIG_DABASE_TP_EDGE_MOTION app PRIVATE tp_edge_motion.c)
# dabase_v2: pointer acceleration curve, same reason.
target_sources_ifdef(CONFIG_DABASE_TP_POINTER_ACCEL app PRIVATE tp_ptr_accel.c)
# dabase_v2: scroll scaler with a console-tunable divisor, same reason.
target_sources_ifdef(CONFIG_DABASE_TP_SCROLL_SCALE app PRIVATE tp_scroll_scale.c)
# dabase_v2: full-notch game wheel output while layer 4 (gaming) is active.
target_sources_ifdef(CONFIG_DABASE_TP_GAME_WHEEL app PRIVATE tp_game_wheel.c)
# dabase_v2: multi-instance temp layer (one per pad) on the split central.
target_sources_ifdef(CONFIG_DABASE_TP_TEMP_LAYER app PRIVATE tp_temp_layer.c)

