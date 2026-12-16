#!/usr/bin/env python3
"""Generate config/chords.dtsi from sartak's chords.json.

Source data: https://github.com/sartak/keyboard/blob/b1df468b0517fc0d2506d1ba4aa1dad05834b34a/chords.json
The file is vendored at tools/sartak-chords.json.

Port choices for the dabase_v2 layout (default layer):
  - a..z, apostrophe, period and Bksp map to their existing default-layer keys.
  - Dup maps to the Z key (position 25) or the / key (position 34). Z appears in
    none of the 564 chords, so the 95 Dup chords can use it without colliding;
    / is absent from every word chord too. Both keys keep typing "z" and "/"
    normally outside those chords; mo 1 and mo 2 stay plain momentary layers.
  - Shift is the spare key at position 36.
  - Apostrophe is the spare key at position 45.
  - Chord macros arm the sticky "sentence" helper layer (layer 8) via
    &chord_sl 8. That helper only overrides comma/period/apostrophe so it can
    clean up the chord's trailing space without shadowing existing layers.
  - Chord macros reuse the shared &chord_end tail and wrap capitalised words
    around the base macro with sticky Shift; this keeps ZMK's macro .data
    footprint low enough for the Studio dongle build to fit in RAM.
  - Only the 564 documented (non-quiet, non-builtin) chords are generated,
    plus one custom chord: E + Dup -> em dash (Windows Alt+0151).
"""

from __future__ import annotations

import argparse
import html
import itertools
import json
import re
import sys
import unicodedata
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SOURCE = ROOT / "tools" / "sartak-chords.json"
DEFAULT_OUTPUT = ROOT / "config" / "chords.dtsi"
DEFAULT_DOC_OUTPUT = ROOT / "docs" / "chords.md"

# Logical key name -> one or more physical positions on the default layer.
# Positions are matrix-transform indices (row * 12 + column in the 4x12 map).
KEY_POSITIONS: dict[str, tuple[int, ...]] = {
    "q": (1,),
    "w": (2,),
    "f": (3,),
    "p": (4,),
    "b": (5,),
    "j": (6,),
    "l": (7,),
    "u": (8,),
    "y": (9,),
    "a": (13,),
    "s": (14,),
    "r": (15,),
    "t": (16,),
    "g": (17,),
    "m": (18,),
    "n": (19,),
    "e": (20,),
    "i": (21,),
    "o": (22,),
    "z": (25,),
    "x": (26,),
    "c": (27,),
    "d": (28,),
    "v": (29,),
    "k": (30,),
    "h": (31,),
    ".": (33,),
    "Bksp": (42,),
    "'": (45,),  # spare bottom-row key, right of Enter
    "Dup": (25, 34),  # the Z key or the / key; neither appears in any other chord
}

SHIFT_POSITION = 36  # spare bottom-row key, left of Mute
BASE_LAYER = 0
SENTENCE_LAYER = 8
CHORD_LAYERS = (BASE_LAYER, SENTENCE_LAYER)
COMBO_TIMEOUT_MS = 60

# Existing combos left in config/dabase_v2.keymap. Used only to assert that no
# generated chord contains one of these sets as a subset.
EXISTING_COMBOS: dict[str, set[int]] = {
    "gaming": {41, 42},
    "hophopclick": {27, 26},
    "resetBT": {10, 34},
    "clearBT": {6, 10},
    "esc": {10, 43},
    "hophopclick2": {32, 33},
}

SIMPLE_KEYS = {
    " ": "SPC",
    "!": "EXCL",
    "'": "APOS",
    ",": "COMMA",
    ".": "DOT",
    "/": "SLASH",
    ":": "COLON",
    ";": "SEMI",
    "@": "AT",
    "-": "MINUS",
    "*": "ASTERISK",
    "`": "GRAVE",
    "\\": "BACKSLASH",
    "\n": "RETURN",
    "\b": "BSPC",
    "?": "QMARK",
    "<Up>": "UP",
    "<Down>": "DOWN",
    "<Left>": "LEFT",
    "<Right>": "RIGHT",
}


@dataclass
class Chord:
    slug: str
    combo: list[str]
    base_text: str
    shift_text: str | None
    exact: bool
    skip_sentence: bool
    base_output: str
    shift_output: str | None
    custom: str | None = None

    @property
    def base_macro(self) -> str:
        return f"ch_{self.slug}"

    @property
    def shift_macro(self) -> str:
        return f"ch_s_{self.slug}"


def ascii_fold(text: str) -> str:
    """Fold accented characters to ASCII, e.g. Pok\u00e9mon -> Pokemon."""
    return "".join(
        ch for ch in unicodedata.normalize("NFKD", text) if not unicodedata.combining(ch)
    )


def press_tokens(text: str, exact: bool) -> list[str]:
    """Translate a chord output into ZMK &kp/&sk bindings."""
    if not exact:
        text += " "

    tokens: list[str] = []
    i = 0
    while i < len(text):
        if text[i] == "<":
            end = text.find(">", i)
            if end != -1:
                tag = text[i : end + 1]
                if tag not in SIMPLE_KEYS:
                    raise ValueError(f"Unsupported tag {tag!r} in chord output")
                tokens.append(f"&kp {SIMPLE_KEYS[tag]}")
                i = end + 1
                continue

        ch = text[i]
        i += 1
        if ch in SIMPLE_KEYS:
            tokens.append(f"&kp {SIMPLE_KEYS[ch]}")
        elif "a" <= ch <= "z":
            tokens.append(f"&kp {ch.upper()}")
        elif "A" <= ch <= "Z":
            tokens.append(f"&kp LS({ch})")
        elif "0" <= ch <= "9":
            tokens.append(f"&kp NUM_{ch}")
        else:
            raise ValueError(f"Unsupported character {ch!r} (U+{ord(ch):04X}) in chord output")
    return tokens


def slugify(text: str) -> str:
    slug = re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")
    return (slug or "chord")[:16].rstrip("_") or "chord"


def parse_chords(source: Path) -> tuple[list[Chord], list[str]]:
    raw = json.loads(source.read_text(encoding="utf-8"))
    warnings: list[str] = []
    used_slugs: set[str] = set()
    chords: list[Chord] = []

    for item in raw["chords"]:
        if not isinstance(item, dict):
            continue
        if item.get("builtin") or item.get("quiet"):
            continue
        if not item.get("combo"):
            continue

        unsupported = {"behavior", "hold", "sentenceShift"} & item.keys()
        if unsupported:
            raise ValueError(
                f"Unsupported fields {sorted(unsupported)} in chord {item.get('combo')}"
            )

        combo = list(item["combo"])
        unknown = [key for key in combo if key not in KEY_POSITIONS]
        if unknown:
            raise ValueError(f"Unsupported chord keys {unknown} in {combo}")

        if "output" not in item:
            raise ValueError(f"Chord {combo} has no output")

        raw_output = item["output"]
        base_src = raw_output[0] if isinstance(raw_output, list) else raw_output

        if "shift" in item:
            shift_src = item["shift"]
            if isinstance(shift_src, list):
                shift_src = shift_src[0]
        else:
            first = base_src[0]
            upper = first.upper()
            shift_src = None if upper == first else upper + base_src[1:]

        folded_base = ascii_fold(base_src)
        folded_shift = ascii_fold(shift_src) if shift_src is not None else None
        if folded_base != base_src:
            warnings.append(f"{combo}: folded output {base_src!a} -> {folded_base!r}")
        if shift_src is not None and folded_shift != shift_src:
            warnings.append(
                f"{combo}: folded shifted output {shift_src!a} -> {folded_shift!r}"
            )

        exact = bool(item.get("exact", False))
        skip_sentence = bool(item.get("skipSentence", False))

        # Shifted variant is only useful when it differs from the base output.
        if folded_shift == folded_base:
            folded_shift = None

        stem = slugify(folded_base)
        slug = stem
        suffix = 2
        while slug in used_slugs:
            slug = f"{stem}_{suffix}"
            suffix += 1
        used_slugs.add(slug)

        chord = Chord(
            slug=slug,
            combo=combo,
            base_text=base_src,
            shift_text=shift_src,
            exact=exact,
            skip_sentence=skip_sentence,
            base_output=folded_base,
            shift_output=folded_shift,
        )
        # Validate token translation now for clearer errors.
        press_tokens(chord.base_output, chord.exact)
        if chord.shift_output is not None:
            press_tokens(chord.shift_output, chord.exact)
        chords.append(chord)

    # Custom chord: E + Dup (E + /Z or E + Z) -> em dash, via Windows Alt+0151.
    chords.append(
        Chord(
            slug="em_dash",
            combo=["e", "Dup"],
            base_text="—",
            shift_text=None,
            exact=False,
            skip_sentence=False,
            base_output="—",
            shift_output=None,
            custom="alt_em_dash",
        )
    )

    return chords, warnings


def expand_combo(combo: list[str]) -> list[tuple[str, list[int]]]:
    """Return (variant suffix, sorted positions) for every Dup-key variant."""
    option_lists = [KEY_POSITIONS[key] for key in combo]
    results: list[tuple[str, list[int]]] = []
    for choice in itertools.product(*option_lists):
        positions = sorted(choice)
        suffix = ""
        if "Dup" in combo:
            dup_pos = choice[combo.index("Dup")]
            suffix = "_z" if dup_pos == 25 else "_slash"
        results.append((suffix, positions))
    return results


def macro_node(
    name: str,
    bindings: list[str],
    sentence_layer: int | None,
    *,
    share_sentence_tail: bool = False,
) -> str:
    """Build one macro node.

    A plain word macro normally ends with &kp SPC + &chord_sl 8. Sharing that
    two-binding tail via the single chord_end macro saves one binding of RAM
    per word (ZMK keeps macro binding arrays in .data, not .rodata).
    """
    all_bindings = list(bindings)
    if sentence_layer is not None:
        if share_sentence_tail:
            if all_bindings[-1] != "&kp SPC":
                raise ValueError(f"{name}: expected trailing &kp SPC for share_sentence_tail")
            all_bindings[-1] = "&chord_end"
        else:
            all_bindings.append(f"&chord_sl {sentence_layer}")
    binding_text = " ".join(all_bindings)
    return (
        f"        {name}: {name} {{\n"
        f'            compatible = "zmk,behavior-macro";\n'
        f"            #binding-cells = <0>;\n"
        f"            tap-ms = <1>;\n"
        f"            wait-ms = <1>;\n"
        f"            bindings = <{binding_text}>;\n"
        f"        }};\n"
    )


def combo_node(
    name: str, binding: str, positions: list[int], layers: tuple[int, ...], timeout_ms: int
) -> str:
    layer_text = " ".join(str(layer) for layer in layers)
    pos_text = " ".join(str(pos) for pos in positions)
    return (
        f"        {name} {{\n"
        f"            bindings = <{binding}>;\n"
        f"            key-positions = <{pos_text}>;\n"
        f"            layers = <{layer_text}>;\n"
        f"            timeout-ms = <{timeout_ms}>;\n"
        f"        }};\n"
    )


def generate(chords: list[Chord]) -> str:
    header = """/*
 * GENERATED FILE - do not edit by hand.
 *
 * Sartak-style word chording for dabase_v2.
 * Source: sartak/keyboard chords.json @ b1df468b0517fc0d2506d1ba4aa1dad05834b34a
 * Regenerate: python tools/gen_sartak_chords.py
 *
 * Layout hooks expected in config/dabase_v2.keymap:
 *   - position 25: &kp Z              (types z; Dup in the 95 chords)
 *   - position 34: &kp SLASH          (types /; alternate Dup in those chords)
 *   - position 36: &kp LSHFT          (Shift for capitalised chords)
 *   - position 40: &mo 2              (left layer key, untouched)
 *   - position 43: &mo 1              (right layer key, untouched)
 *   - position 45: &kp APOS           (apostrophe chords)
 *   - this file included after the keymap node, appending layer 8
 *   - existing combos gaming / hophopclick / resetBT(10,34) / clearBT / esc /
 *     hophopclick2 are kept
 */

/ {
    behaviors {
        // Sticky layer used at the end of a chord macro. It is armed only
        // until the next keypress (or the timeout), so layer 0 and the user's
        // own hold layers stay active underneath it.
        chord_sl: chord_sticky_layer {
            compatible = "zmk,behavior-sticky-key";
            #binding-cells = <1>;
            release-after-ms = <5000>;
            quick-release;
            bindings = <&mo>;
        };

        // Sticky Shift armed after a sentence-ending period.
        chord_sk: chord_sticky_shift {
            compatible = "zmk,behavior-sticky-key";
            #binding-cells = <1>;
            release-after-ms = <5000>;
            quick-release;
            ignore-modifiers;
            bindings = <&kp>;
        };
    };

    macros {
        // Sentence helpers live on layer 8. They stay armed after a period so
        // repeated periods clean up correctly; comma/apostrophe let the sticky
        // layer drop after one use.
        chord_period: chord_period {
            compatible = "zmk,behavior-macro";
            #binding-cells = <0>;
            tap-ms = <1>;
            wait-ms = <1>;
            bindings = <&kp BSPC &kp DOT &kp SPC &chord_sk LSHFT &chord_sl 8>;
        };

        chord_comma: chord_comma {
            compatible = "zmk,behavior-macro";
            #binding-cells = <0>;
            tap-ms = <1>;
            wait-ms = <1>;
            bindings = <&kp BSPC &kp COMMA &kp SPC>;
        };

        chord_apos: chord_apos {
            compatible = "zmk,behavior-macro";
            #binding-cells = <0>;
            tap-ms = <1>;
            wait-ms = <1>;
            bindings = <&kp BSPC &kp APOS>;
        };

        // Shared tail for a normal word: trailing space, then arm the helper
        // layer. Kept as one nested macro so the ~560 word macros only need a
        // single &chord_end binding instead of &kp SPC + &chord_sl 8.
        chord_end: chord_end {
            compatible = "zmk,behavior-macro";
            #binding-cells = <0>;
            tap-ms = <1>;
            wait-ms = <1>;
            bindings = <&kp SPC &chord_sl 8>;
        };
"""

    out: list[str] = [header]
    warnings: list[str] = []
    max_macro_bindings = 0
    max_combo_keys = 0
    combo_nodes: list[str] = []
    seen_combos: dict[tuple[tuple[int, ...], tuple[int, ...]], str] = {}

    for chord in chords:
        base_sentence_layer = None if chord.skip_sentence else SENTENCE_LAYER
        if chord.custom == "alt_em_dash":
            # Windows Alt code for U+2014 (em dash): hold Alt, tap 0151 on the
            # numeric keypad, release Alt; then the normal space+helper tail.
            out.append(
                f"        {chord.base_macro}: {chord.base_macro} {{\n"
                f'            compatible = "zmk,behavior-macro";\n'
                f"            #binding-cells = <0>;\n"
                f"            wait-ms = <40>;\n"
                f"            tap-ms = <40>;\n"
                f"            bindings = <&macro_press &kp LALT &macro_tap "
                f"&kp KP_N0 &kp KP_N1 &kp KP_N5 &kp KP_N1 "
                f"&macro_release &kp LALT &macro_tap &chord_end>;\n"
                f"        }};\n"
            )
            max_macro_bindings = max(max_macro_bindings, 16)
            base_tokens = []
        else:
            base_tokens = press_tokens(chord.base_output, chord.exact)
            share_base_tail = base_sentence_layer is not None and not chord.exact
            out.append(
                macro_node(
                    chord.base_macro,
                    base_tokens,
                    base_sentence_layer,
                    share_sentence_tail=share_base_tail,
                )
            )
            max_macro_bindings = max(
                max_macro_bindings,
                len(base_tokens)
                + (1 if base_sentence_layer is not None else 0)
                - (1 if share_base_tail else 0),
            )

        shift_tokens = None
        if chord.shift_output is not None:
            canonical_shift = chord.base_output[:1].islower() and (
                chord.shift_output == chord.base_output[0].upper() + chord.base_output[1:]
            )
            shift_tokens = press_tokens(chord.shift_output, chord.exact)
            if canonical_shift:
                # Press Shift once (sticky), then reuse the base word macro.
                # This avoids duplicating every capitalised word's binding list.
                out.append(
                    macro_node(
                        chord.shift_macro,
                        ["&chord_sk LSHFT", f"&{chord.base_macro}"],
                        None,
                    )
                )
                max_macro_bindings = max(max_macro_bindings, 2)
            else:
                shift_sentence_layer = None if chord.skip_sentence else SENTENCE_LAYER
                share_shift_tail = shift_sentence_layer is not None and not chord.exact
                out.append(
                    macro_node(
                        chord.shift_macro,
                        shift_tokens,
                        shift_sentence_layer,
                        share_sentence_tail=share_shift_tail,
                    )
                )
                max_macro_bindings = max(
                    max_macro_bindings,
                    len(shift_tokens)
                    + (1 if shift_sentence_layer is not None else 0)
                    - (1 if share_shift_tail else 0),
                )

        for suffix, positions in expand_combo(chord.combo):
            if len(set(positions)) != len(positions):
                raise ValueError(f"Duplicate physical position in {chord.combo}: {positions}")

            for existing_name, existing_positions in EXISTING_COMBOS.items():
                if existing_positions <= set(positions):
                    raise ValueError(
                        f"Generated chord {chord.slug} {positions} contains existing combo "
                        f"{existing_name} {sorted(existing_positions)}"
                    )

            base_name = f"c_{chord.slug}{suffix}"
            base_key = (tuple(positions), CHORD_LAYERS)
            if base_key in seen_combos:
                raise ValueError(
                    f"Duplicate combo positions {positions} for {base_name} and "
                    f"{seen_combos[base_key]}"
                )
            seen_combos[base_key] = base_name
            max_combo_keys = max(max_combo_keys, len(positions))
            combo_nodes.append(
                combo_node(
                    base_name,
                    f"&{chord.base_macro}",
                    positions,
                    CHORD_LAYERS,
                    COMBO_TIMEOUT_MS,
                )
            )

            if shift_tokens is not None:
                shifted_positions = sorted(positions + [SHIFT_POSITION])
                if len(set(shifted_positions)) != len(shifted_positions):
                    raise ValueError(
                        f"Duplicate physical position in shifted chord {chord.slug}: "
                        f"{shifted_positions}"
                    )
                shifted_name = f"cs_{chord.slug}{suffix}"
                shifted_key = (tuple(shifted_positions), CHORD_LAYERS)
                if shifted_key in seen_combos:
                    raise ValueError(
                        f"Duplicate combo positions {shifted_positions} for {shifted_name} "
                        f"and {seen_combos[shifted_key]}"
                    )
                seen_combos[shifted_key] = shifted_name
                max_combo_keys = max(max_combo_keys, len(shifted_positions))
                combo_nodes.append(
                    combo_node(
                        shifted_name,
                        f"&{chord.shift_macro}",
                        shifted_positions,
                        CHORD_LAYERS,
                        COMBO_TIMEOUT_MS,
                    )
                )

    out.append("    };\n\n    combos {\n")
    out.extend(combo_nodes)
    out.append("    };\n\n")

    # Layer 8: sticky punctuation cleanup. Everything else is transparent so
    # layer 0 (and whichever other layer is active) keeps handling it.
    layer_bindings = ["&trans"] * 48
    layer_bindings[32] = "&chord_comma"
    layer_bindings[33] = "&chord_period"
    layer_bindings[45] = "&chord_apos"

    rows = []
    for row in range(4):
        cells = layer_bindings[row * 12 : (row + 1) * 12]
        left = "  ".join(f"{cell:<12}" for cell in cells[:6])
        right = "  ".join(f"{cell:<12}" for cell in cells[6:])
        rows.append(f"                {left} /**/ {right}".rstrip())

    out.append("    keymap {\n")
    out.append("        chord_sentence_layer {\n")
    out.append("            bindings = <\n")
    out.append("\n".join(rows) + "\n")
    out.append("            >;\n")
    out.append("        };\n")
    out.append("    };\n")
    out.append("};\n")

    stats = {
        "chords": len(chords),
        "shifted_chords": sum(1 for chord in chords if chord.shift_output is not None),
        "combo_nodes": len(combo_nodes),
        "max_combo_keys": max_combo_keys,
        "max_macro_bindings": max_macro_bindings,
    }
    # Stash stats for main(); argparse check mode also needs warnings.
    generate.stats = stats  # type: ignore[attr-defined]
    generate.warnings = warnings  # type: ignore[attr-defined]
    return "".join(out)


def _display_key(key: str) -> str:
    if key == "Dup":
        return "/Z"
    if key == "Bksp":
        return "Bksp"
    if key == "'":
        return "Apos"
    if len(key) == 1:
        return key.upper()
    return key


def _render_output(text: str, exact: bool) -> str:
    rendered = text.replace("\b", "⌫").replace("\n", "↵")
    for tag, glyph in (
        ("<Up>", "↑"),
        ("<Down>", "↓"),
        ("<Left>", "←"),
        ("<Right>", "→"),
    ):
        rendered = rendered.replace(tag, glyph)
    code = html.escape(rendered, quote=False).replace("|", "&#124;")
    suffix = " <em>(no space)</em>" if exact else ""
    return f"<code>{code}</code>{suffix}"


def _keys_text(chord: Chord) -> str:
    return " + ".join(_display_key(key) for key in chord.combo)


def generate_markdown(chords: list[Chord]) -> str:
    """Human-readable cheat sheet using the dabase_v2 key names."""
    dup_count = sum(1 for chord in chords if "Dup" in chord.combo)
    shifted_count = sum(1 for chord in chords if chord.shift_output is not None)

    headings = {1: "1 character", 2: "2 characters", 3: "3 characters", 4: "More"}

    def bucket(chord: Chord) -> int:
        return min(len(chord.base_output), 4)

    groups: dict[int, list[Chord]] = {}
    for chord in chords:
        groups.setdefault(bucket(chord), []).append(chord)

    for bucket_id, group in groups.items():
        if bucket_id == 4:
            group.sort(
                key=lambda chord: (
                    len(chord.base_output),
                    chord.base_output.lower(),
                    _keys_text(chord),
                )
            )
        else:
            group.sort(key=lambda chord: (chord.base_output.lower(), _keys_text(chord)))

    lines: list[str] = [
        "# Chording cheat sheet",
        "",
        "Generated by `tools/gen_sartak_chords.py` from `tools/sartak-chords.json`",
        "(upstream `b1df468`). Matches `config/chords.dtsi`: "
        f"**{len(chords)} chords**, {dup_count} using **/Z** (slash or Z) as the "
        f"key-repeat/Dup position, {shifted_count} with a shifted form.",
        "",
        "## How to read this",
        "",
        "- Sections are grouped by output length in characters (not counting the "
        "automatic trailing space). **More** is 4+ characters, sorted shortest first.",
        "- Press every key in **Keys** within 60 ms; order does not matter.",
        "- Keys are your base-layer keys: **/Z** is the **key-repeat (Dup)** position — "
        "press either **`/`** or **`Z`**; **Apos** is spare key 45, **Bksp** is the "
        "right-thumb Backspace key, and `.` is period.",
        "- Outputs include a trailing space unless marked *(no space)*. "
        "`⌫` is Backspace, `↵` is Return, `↑` is Up.",
        "- **+ Shift** is what the same chord emits while holding the spare Shift key "
        "(position 36). `—` means no shifted chord is defined.",
        "- Only the **Types** output is emitted by this ZMK branch. Alternate forms in "
        "sartak's data (e.g. `state → states → stated → stating`) are not implemented.",
        f"- **/Z = key-repeat/Dup** in all {dup_count} Dup chords: in any row "
        "containing `/Z`, press either `/` or `Z` — whichever is more comfortable. "
        "Outside those chords Z still types `z` and `/` still types `/`. There is no "
        "standalone repeat key in this branch; mo 1 and mo 2 are normal layers.",
        "- After a word chord, `.`, `,` and `Apos` clean up its trailing space; `.` also "
        "arms sticky Shift for the next word. See the README section \"Word chording\".",
        "",
    ]

    for bucket_id in sorted(groups):
        group = groups[bucket_id]
        lines.extend(
            [
                f"## {headings[bucket_id]} ({len(group)} "
                f"chord{'s' if len(group) != 1 else ''})",
                "",
                "| Keys | Types | + Shift |",
                "|---|---|---|",
            ]
        )
        for chord in group:
            keys = _keys_text(chord)
            types = _render_output(chord.base_output, chord.exact)
            shifted = (
                _render_output(chord.shift_output, chord.exact)
                if chord.shift_output is not None
                else "—"
            )
            lines.append(f"| {keys} | {types} | {shifted} |")
        lines.append("")

    return "\n".join(lines).rstrip() + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--doc-output", type=Path, default=DEFAULT_DOC_OUTPUT)
    parser.add_argument(
        "--check",
        action="store_true",
        help="fail if --output or --doc-output differs from freshly generated output",
    )
    args = parser.parse_args()

    chords, parse_warnings = parse_chords(args.source)
    text = generate(chords)
    doc_text = generate_markdown(chords)
    stats = generate.stats  # type: ignore[attr-defined]
    warnings = parse_warnings + generate.warnings  # type: ignore[attr-defined]

    for warning in warnings:
        print(f"warning: {warning}", file=sys.stderr)

    if args.check:
        for path, expected in ((args.output, text), (args.doc_output, doc_text)):
            if not path.exists():
                print(f"{path} does not exist", file=sys.stderr)
                return 1
            if path.read_text(encoding="utf-8") != expected:
                print(f"{path} is out of date", file=sys.stderr)
                return 1
            print(f"{path} is up to date")
    else:
        args.output.write_text(text, encoding="utf-8", newline="\n")
        args.doc_output.parent.mkdir(parents=True, exist_ok=True)
        args.doc_output.write_text(doc_text, encoding="utf-8", newline="\n")
        print(f"wrote {args.output}")
        print(f"wrote {args.doc_output}")

    print(
        f"chords={stats['chords']} shifted={stats['shifted_chords']} "
        f"combos={stats['combo_nodes']} max_keys={stats['max_combo_keys']} "
        f"max_macro_bindings={stats['max_macro_bindings']} "
        f"queue_min={stats['max_macro_bindings'] * 2 + 8}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
