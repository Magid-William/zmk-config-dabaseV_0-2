# Vendored Azoteq TPS43 trackpad driver

Source: https://github.com/beekeeb/zmk_driver_azoteq

- Upstream commit: `c329f30` ("allow user to customize tap-time,tap-distance,hold-time")
- License: MIT (see `LICENSE`), Copyright (c) 2025 Mariano Uvalle
- Copies: `tps43.c`, `tps43.h`, `tps43_idle_sleeper.c` and the devicetree
  bindings in `dts/bindings/input/azoteq,tps43-*.yaml` are unmodified except
  for the polling patch below.

## Local patch: RDY-less polling

The dabase_v2 PCB does not route the TPS43 RDY line, and the upstream driver
only reads the report window from the RDY GPIO interrupt. Without a patch it
would handshake, configure the pad and then never read touch data.

When the devicetree node has no `rdy-gpios`, the driver now reads on a
`k_work_delayable` timer instead:

- `CONFIG_INPUT_TPS43_POLL_INTERVAL_MS` (default 5 ms) while a finger is down
- `CONFIG_INPUT_TPS43_POLL_IDLE_INTERVAL_MS` (default 20 ms) while untouched
- the poll is cancelled when the pad is suspended and restarted on resume
- `EVENT_MODE` stays off without RDY: it suppresses the communication window
  until an event occurs, so every poll would be NACKed
- a NACKed read is retried after 250 us (datasheet 8.8.2, "Force
  Communication": a low-power pad NACKs the first addressing on purpose)
- an empty window between two report windows does not end a touch, and
  `BTN_TOUCH` is not reported by default (`CONFIG_INPUT_TPS43_REPORT_TOUCH`),
  because ZMK maps it to a held left mouse button
- scroll reports both wheel axes by default
  (`CONFIG_INPUT_TPS43_SCROLL_BOTH_AXES`) and carries sub-count remainders
  so slow scrolls are not truncated. NOTE: the IQS5xx gesture engine
  resolves each scroll window to a single axis before reporting (measured:
  dx=0/dy=N or dx=N/dy=0), so diagonal scrolling cannot be produced from
  the scroll gesture on this pad.
- `CONFIG_INPUT_TPS43_JITTER_GATE_COUNTS` (default 2) accumulates sub-threshold
  per-axis deltas and only releases them when an axis reaches the count, so
  the resting finger's +-1 counts do not drive the sensitivity remainder into
  1 px steps
- `CONFIG_INPUT_TPS43_JITTER_MIN_RUN` (default 2) additionally requires a
  movement run of that many reports: a report with no movement ends the run,
  so isolated one-report blips are dropped. Measured on a resting finger, the
  count gate alone still emitted 82 reports per 8 s, which the layer-6 scroll
  path turns into full wheel ticks; the run gate cuts that to 11
- `CONFIG_INPUT_TPS43_POWER_POLICY` (dabase_v2) gates the pad's VCC rail on
  ZMK's activity state, ported from the TrackPoint field fix: cut on idle,
  restore on activity or USB, then re-run the whole init because the IQS5xx
  loses its registers on power loss; the I2C pins go to their sleep state
  (bias disabled) while the rail is down
- `CONFIG_DABASE_TP_KEEPALIVE` (always on for these shields) is a global
  `tpkeep` behavior plus a split-central layer-4 listener. While gaming is
  active it broadcasts every 10 s; the right half turns each call into an
  unused-position (47) activity pulse, so it never reaches idle and the rail
  policy above never cuts VCC. Leaving layer 4 or losing the split link stops
  the pulses and restores the normal idle cut
- `CONFIG_DABASE_TP_GAME_WHEEL` (dongle overlay) adds `tp_game_wheel` to the
  pad listener's base chain. It leaves desktop scrolling untouched, but while
  layer 4 (gaming) is active it accumulates smooth wheel units into full
  standard notches (16 units -> one 120-unit host click), stops partial events
  and drops horizontal drift, so games that ignore fractional wheel deltas
  see a normal mouse wheel. Live tunable with `dabase_gamewheel` (default 16)
- `CONFIG_INPUT_TPS43_RAW_DIAG` prints the raw report window for bring-up

## Local patch: trackpoint-style velocity mode (exp/tps43-trackpoint)

With `CONFIG_INPUT_TPS43_TRACKPOINT` (enabled in `dabase_v2_right.conf`) the
driver extends the report-window read through `ABS_X`/`ABS_Y`, stores the first
single-finger position as a landing anchor, and emits `REL_X`/`REL_Y` from the
offset to that anchor.

It does this only while `CONFIG_INPUT_TPS43_TRACKPOINT_LAYER` is active
(default 6, the hold-J scroll layer). Every other layer keeps the ordinary
relative trackpad pointer. `-1` keeps the old all-layers behaviour.

- inside `CONFIG_INPUT_TPS43_TRACKPOINT_DEADZONE_RADIUS_COUNTS` (default 38
  counts, ~0.75 mm radius / 1.5 mm diameter) nothing moves
- speed ramps to `..._MAX_SPEED` (default 1000 px/s) at
  `..._RADIUS_COUNTS` (default 512 counts, ~10 mm)
- the radial sensitivity curve is smooth and monotone through
  radius/speed = 0/0, 10/3, 50/20, 80/80, 90/100, 100/300; the first 90% of
  the circle is fine control up to the nominal 1x speed, then the last 10%
  ramps to 3x
- the radius is anchor-relative and is never clipped to the pad; landing near
  an edge only reduces the usable travel in that direction
- a real second finger, or a lift, drops the anchor; a single empty poll
  window mid-touch does not
- leaving the target layer mid-touch drops the anchor and resumes the normal
  relative path

Everything is tunable over the shell on COM8 (115200):

```
tps43_tp status
tps43_tp mode on|off|toggle
tps43_tp layer 6                # velocity only on hold-J scroll; off/-1 = all
tps43_tp deadzone_mm 1.5        # diameter, matches how it is described
tps43_tp deadzone_counts 38     # radius in raw counts
tps43_tp radius_mm 10           # full-speed radius
tps43_tp radius_counts 512
tps43_tp speed 1000             # px/s at full radius
tps43_tp mm 51                  # counts per mm
tps43_tp diag on|off|toggle
tps43_tp reanchor
```

Everything else (init sequence, ACK_RESET, ATI, configuration writes,
gestures, power management) is upstream behaviour.
