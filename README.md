# dabase v2 - edge motion + touchpad scroll

Hold **J** and scroll with one finger. When the finger runs out of pad, the
scroll keeps going. Same on the normal layers: move the cursor into the
border and it keeps moving instead of stopping dead.

That is the whole idea: the pad has an edge, the feature takes it away.

```
  before: finger ........................> ▒│  cursor stops at the bezel

  after: finger .........................> ▒│──▶──▶──▶ keeps going
```

The border push is called **EdgeMotion** in the Synaptics touchpad drivers.
The part on top of it here is momentum: the push starts at the speed the
finger arrived with, so a slow drift crawls and a flick flies.

---

## Word chording

Sartak-style word chording is enabled on the dongle (`config/chords.dtsi`,
generated from `tools/sartak-chords.json` at upstream commit `b1df468`).
The full per-chord cheat sheet is generated at
[`docs/chords.md`](docs/chords.md), grouped by output character count.

- **564 documented chords** plus a custom em-dash chord: press all keys of a
  combo within 60 ms. A chord emits its output plus a trailing space unless
  marked otherwise.
- **Shift** (bottom-row spare key 36, left of Mute) + chord emits the
  capitalized form (or the chord's custom shifted form).
- **Dup** in the 95 sartak Dup chords (and the custom em-dash chord) is the
  **Z key (position 25)** or the **`/` key (position 34)** — use either. Neither appears in any other chord. Outside
  those chords Z still types `z` and `/` still types `/`; `; + /` resetBT still
  works because no Dup chord uses `;`. `mo 2` and `mo 1` are back to their
  original plain momentary layer keys, so layer access is immediate again.
  There is no standalone key-repeat key in this setup (and ZMK still has no
  alternate-word cycling after a chord).
- **Apostrophe** is on bottom-row spare key 45 (right of Enter), so suffix
  chords (`n't`, `'ve`, `'re`, `'s`, `'d`, `'ll`) and the pangram work.
- **Em dash**: `E + /Z` (or `E + Z`) emits `— ` using the Windows numeric-keypad
  Alt code Alt+0151 (**NumLock must be on**). It ends with a trailing space and
  arms the sentence helper like a word chord.
- **Sentence cleanup**: after a word chord, layer 8 is armed as a sticky
  helper layer. `.` removes the trailing space, inserts `. ` and arms sticky
  Shift for the next word; `,` removes the space and inserts `, `;
  apostrophe removes the space. Everything else on layer 8 is transparent.
  Existing layers 0-7 are unchanged.
- Word chords are active on layer 0 and the helper layer 8 only, so they do
  not fire while you hold symbol, arrows, mouse, gaming, scroll or volume
  layers.
- The old `q + b` resetBT combo moved to `; + /` (`10 34`). The `a + o` hamza
  combo was removed. All other existing combos are unchanged.
- All 564 documented chords are present plus the custom em-dash chord (565
  total). `Pokemon` uses ASCII when shifted (`Pokemon`, not `Pokémon`), because
  ZMK has no portable `é` keycode.

Regenerate with:

```
python tools/gen_sartak_chords.py
```

The keymap only appends `#include "chords.dtsi"` and the dongle config raises
the behavior queue size. The dongle is still the only firmware you need to
flash; the Studio dongle build also fits in RAM (93% used).

---

## The pad

40 x 35 mm, 2048 x 1792 counts, about 51 counts per millimetre.

```
              40 mm  (2048 counts)
        ┌───────────────────────────────┐
        │▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒│ ┐ top: 5 mm
        │▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒│ ┘ 256 counts
        │▒                             ▒│
   35   │▒        finger area          ▒│ sides: 3.1 mm
   mm   │▒                             ▒│ 160 counts
        │▒                             ▒│
        │▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒▒│ ┐ bottom: 3.1 mm
        └───────────────────────────────┘ ┘ 160 counts
             corners push diagonally
```

Each side has its own width (`margin-top-counts`, `margin-right-counts`,
`margin-bottom-counts`, `margin-left-counts`); anything unset falls back to
`edge-margin-counts`. Left and top are wider on purpose.

While a finger sits in that border, `tp_edge_motion` keeps emitting ordinary
relative deltas towards the edge. They are added to the pad's own deltas, not
swapped for them, so the hand-over at the border is seamless.

---

## Only when you come from the inside

Landing a finger on a border band does nothing. The push starts only when the
finger was seen in the finger area and then crossed outwards into the band.
That "entered the zone" state is cleared on every new touch, so a tap or a
resting thumb on the edge never drags the pointer away.

```
  touch down in the band          nothing. No crossing, no push.

  middle ───────────────▶▒│──▶──▶  push starts, and holds until liftoff.
```

Synaptics has the same rule, and the switch that turns it off is called
**EdgeMotionAlways**. It exists here too, off by default:

```
dabase_edge always on     push from anywhere in a band (the first builds)
dabase_edge always off    back to the crossing rule
```

---

## Two paths, one source of movement

The edge deltas are plain finger deltas, so whatever the active layer does
with finger deltas also happens at the border. No special "scroll mode" in
the edge code.

```mermaid
flowchart LR
    pad["TPS43 pad<br/>(right half)"] -->|"REL X/Y"| listener["input listener<br/>(dongle)"]
    pad -->|"ABS X/Y<br/>40 ms"| edge["tp_edge_motion<br/>border push"]
    edge -->|"REL X/Y<br/>10 ms"| listener
    listener -->|"hold J, layer 6"| wheel["divide by 8<br/>wheel ticks"]
    listener -->|"hold K, layer 7"| volume["volume keys"]
    listener -->|"other layers"| cursor["cursor movement"]
```

Everything runs on the **dongle** because it is the only part that knows the
keymap layers. The pad half just streams its deltas and its absolute
position; no extra traffic is generated by the border push.

---

## Layers

| layer | how | what the pad does |
|------:|-----|-------------------|
| 0 | default | cursor |
| 1 | symbol | cursor |
| 2 | arrows | cursor |
| 3 | mouse keys | cursor |
| 4 | gaming | cursor; hold **Y** scrolls as standard mouse-wheel clicks; right half kept awake so the pad's VCC stays on |
| 5 | automatic, on touch | thumb cluster gets MB1/MB2/MB3 |
| 6 | hold **J** | one finger scrolls 1:1, 8 counts per wheel unit |
| 7 | hold **K** | one finger changes volume, no border push |

Layer 5 is transparent except the three mouse buttons, so scrolling while
touching works. Layer 7 stops the listener chain, which is also why volume
stays plain.

While layer 4 is active, `tp_game_wheel` in the listener base chain drops
horizontal drift and accumulates the smooth wheel units into full notches (16
HID units, which the smooth-scrolling descriptor turns into a standard
120-unit wheel delta). Partial events are stopped before a report goes out.
Desktop layer 6 stays on the smooth stream, so games that ignore fractional
wheel deltas - GTA V weapon switching - get the same clicks as a normal mouse
wheel.

---

## Momentum

The finger speed is measured from the ABS stream and kept as a peak over the
last 160 ms, because the frame taken at the physical border is already
clamped by the pad. On entering the border the run holds that speed:

```
 speed (counts/s)
  2000 ┤  ╭────────────────────────────  flick in: keeps flying
       │  │
   600 ┤  │     ╭──────────────────────  medium
       │  │     │
   100 ┤  │     │     ╭────────────────  slow drift: keeps crawling
       └──┴─────┴─────┴──────────────────▶ time held at the border
        enter border        no gain added by holding
```

Clamped to 100..2000 counts/s. A finger that arrives at the border without
measurable speed starts at the 100 floor; a touch that *starts* on the border
is not armed at all.

---

## Acceleration

The cursor accelerates with hand speed, the way Raw Accel shapes it on the
desktop - except this runs on the dongle, so Windows stays untouched.

```
 gain
  1.5 ┤                            ╭──────  flick: 1.5x
      │                        ╭───╯
  1.0 ┤────────────────────╭───╯        1:1
      │                ╭───╯
 0.67 ┤────────────────╯                crawl: 0.67x
      └──────┬─────────┬───────┬────► hand speed
            50       108      400     mm/s
                  sync speed
```

The curve is Raw Accel's **synchronous** style with the gain switch: the
sensitivity shape is integrated into a gain table at boot, over
2^-3..2^9 counts/ms in log2 steps of 1/8, and interpolated per report. It is
the same maths as `accel-synchronous.hpp`, so the numbers from a Raw Accel
profile keep their meaning. `sens` is the flat multiplier on top, Raw Accel's
output DPI - 100% is the pad's own 1:1 speed.

| knob | what | default |
|------|------|---------|
| `sens` | flat multiplier, percent | 80 |
| `sync` | centre of the curve, counts/ms | 5 (≈108 mm/s) |
| `motivity` | gain range, 1/m … m | 1.5 |
| `gamma` | how abrupt the change is | 1.0 |
| `smooth` | how softly it tails in and out | 0.5 |
| `cap` | output ceiling, counts/ms (0 = off) | off |
| `avg` | speed averaging half-life, ms | 20 |

Speed is measured from the pad's own deltas: they are accumulated per report
and divided by the elapsed time, then smoothed. The output is integer HID
counts, so each axis carries its fraction - at 0.53x the cursor still moves
smoothly instead of losing every count to truncation.

Only `REL_X`/`REL_Y` are touched. The scroll layer turns X/Y into wheel ticks
before the base chain runs, and the volume layer never reaches it, so both are
unaffected. The edge-motion push is emitted as ordinary deltas, so it is
accelerated too.

```
dabase_accel status        live speed in c/ms and mm/s, current gain
dabase_accel on|off        A/B against the raw pad
dabase_accel sens 100      25% faster than the shipped 80
dabase_accel sync 4        move the knee
dabase_accel reset         back to the devicetree defaults
```

The full parameter set is also in `tools/dongle-console`, a browser page that
talks to the console over Web Serial and plots this curve with a live dot.

---

## Tuning, live from the dongle console

```
dabase_edge status          live zone, armed/engaged state, speed estimate
dabase_edge velocity off    old behaviour: ramp from speed-min to speed-max
dabase_edge always on       push from anywhere in a band (no crossing needed)
dabase_edge margin 96       all four border zones
dabase_edge margin 256 128 128 128   top, right, bottom, left
dabase_edge speed 100 2000  floor and ceiling, in counts/s
dabase_edge ramp 800        ramp length, only used with velocity off
dabase_edge bounds 2048 1792  pad coordinate range
dabase_edge toggle          on/off
dabase_scroll 8             scroll scale, live: 8 counts per wheel tick
dabase_scroll                show the current scale
dabase_gamewheel 16         gaming-layer wheel notch size, live (16 = one 120-unit click)
dabase_gamewheel            show the current game notch size
dabase_accel status          live speed and gain
dabase_accel sens 100        flat multiplier on the curve
```

The scroll scale is a devicetree default in the dongle overlay:

```dts
dabase_scroll_scale: dabase_scroll_scale {
    compatible = "dabase,tp-scroll-scale";
    track-remainders;
    divisor-x = <8>;
    divisor-y = <8>;
};
```

8 counts per wheel unit, about a screen per 2 mm of finger travel. Smaller
scrolls faster; `dabase_scroll 6` (or `dabase_scroll 6 4` for separate axes)
changes it without a rebuild, and it resets to the overlay value on reboot.

---

## Flashing

Only the dongle changes:

```
dabase_v2_dongle.uf2  ->  XIAO BLE (the dongle)
```

The halves are untouched. From the dongle console, without a double-tap:

```
devmem 0x4000051C 32 0x57 ; kernel reboot cold
```

then drag the `.uf2` onto the `XIAO-SENSE` drive.

---

## Where the code lives

| file | what |
|------|------|
| `drivers/input/tp_edge_motion.c` | border push, speed tracking, shell |
| `dts/bindings/input/dabase,tp-edge-motion.yaml` | devicetree properties |
| `drivers/input/tp_ptr_accel.c` | Raw Accel-style curve, live shell |
| `drivers/input/tp_scroll_scale.c` | scroll scale with the live divisor |
| `drivers/input/tp_game_wheel.c` | full-notch game wheel while layer 4 is active, live shell |
| `tools/dongle-console/index.html` | browser console (Web Serial) |
| `boards/shields/dabase_v2/dabase_v2_dongle.overlay` | the two listener chains |
| `drivers/input/tp_abs_pointer.c` | retired anchor/velocity model, kept disabled for A/B |
