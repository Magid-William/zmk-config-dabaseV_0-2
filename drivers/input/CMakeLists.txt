zephyr_library_amend()

zephyr_library_sources_ifdef(CONFIG_INPUT_TPS43 tps43.c)
target_sources_ifdef(CONFIG_INPUT_TPS43 app PRIVATE tps43_idle_sleeper.c)
target_sources_ifdef(CONFIG_INPUT_TPS43_TRACKPOINT app PRIVATE tps43_layer_gate.c)
target_sources_ifdef(CONFIG_INPUT_TPS43_POWER_POLICY app PRIVATE tps43_power_policy.c)
# dabase_v2: central-side velocity processor. Compiled into the app target so
# it can see ZMK's include directory (drivers/input_processor.h, zmk/keymap.h).
target_sources_ifdef(CONFIG_DABASE_TP_ABS_POINTER app PRIVATE tp_abs_pointer.c)
# dabase_v2: laptop-style speed curve for the pad's 1:1 deltas, central side.
target_sources_ifdef(CONFIG_DABASE_POINTER_POWER_CURVE app PRIVATE pointer_power_curve.c)

