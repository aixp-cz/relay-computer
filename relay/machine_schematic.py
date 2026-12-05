#!/usr/bin/env python3
"""Generate machine_schematic.svg: a block-level drawing of the final relay computer.

The computer drawn here is the one verified by ``relay_computer.py``: the
buzzer clocks the whole machine, 161 relays in total, a buzzer period of 5
ticks and 18 periods to HLT for the 3 * 5 program.

Like ``schematic.py`` this is a small layout table plus a few SVG helpers;
every coordinate is derived from the table.  Only the standard library is
used.  Run from the repository root:

    python relay/machine_schematic.py
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).with_name("machine_schematic.svg")

# A4 landscape at 96 dpi.
W, H = 1123, 794

FONT = "'DejaVu Sans Mono', 'Consolas', 'Courier New', monospace"
INK = "#111111"
MUTED = "#555555"
BLOCK_FILL = "#f4f7fb"
FIELD_FILL = "#e9eff8"
CHIP_FILL = "#dde7f4"
LEGEND_FILL = "#fbfbfb"

SVG_NS = "http://www.w3.org/2000/svg"

# ---------------------------------------------------------------------------
# Layout table
# ---------------------------------------------------------------------------

# Clock chain along the top.
CLK_Y, CLK_H = 104, 70
BUZZ_X, BUZZ_W = 60, 150
EDGE_X, EDGE_W = 250, 170
INV_X, INV_W = 500, 150
STEP_X = 455

# Control column on the left and datapath on the right.
LEFT_X, LEFT_W = 60, 300
SEQ_Y, SEQ_H = 220, 170
DEC_Y, DEC_H = 415, 145
SEQ_CX = LEFT_X + LEFT_W // 2

DP_X, DP_Y, DP_W, DP_H = 660, 220, 403, 340
INTERLOCK_CY = 474

# Output row and the bottom legend / stat boxes.
OUT_Y, OUT_H = 585, 40
LEG_Y = 650

_parts: list[str] = []


# ---------------------------------------------------------------------------
# Small SVG helpers
# ---------------------------------------------------------------------------


def text(x, y, s, size=14, anchor="start", weight="normal", fill=INK):
    _parts.append(
        f'<text x="{x}" y="{y}" font-family="{FONT}" font-size="{size}" '
        f'font-weight="{weight}" text-anchor="{anchor}" fill="{fill}">'
        f"{escape(s)}</text>"
    )


def line(x1, y1, x2, y2, width=2, color=INK, arrow=False, dashed=False):
    marker = ' marker-end="url(#arrow)"' if arrow else ""
    dash = ' stroke-dasharray="6 4"' if dashed else ""
    _parts.append(
        f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
        f'stroke-width="{width}"{dash}{marker}/>'
    )


def path(d, width=2, color=INK, arrow=False, dashed=False):
    marker = ' marker-end="url(#arrow)"' if arrow else ""
    dash = ' stroke-dasharray="6 4"' if dashed else ""
    _parts.append(
        f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
        f'stroke-linejoin="round"{dash}{marker}/>'
    )


def rect(x, y, w, h, rx=8, fill="none", stroke=INK, width=2):
    _parts.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" '
        f'fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>'
    )


def dot(x, y, r=3):
    _parts.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{INK}"/>')


def chip(x, y, w, h, label, size=13, bold=False):
    rect(x, y, w, h, rx=5, fill=CHIP_FILL, width=1.2)
    text(
        x + w / 2,
        y + h / 2 + 5,
        label,
        size=size,
        anchor="middle",
        weight="bold" if bold else "normal",
    )


def block(x, y, w, h, title, sub_lines=(), title_size=16):
    rect(x, y, w, h, rx=10, fill=BLOCK_FILL)
    text(x + 14, y + 26, title, size=title_size, weight="bold")
    for i, sub in enumerate(sub_lines):
        text(x + 14, y + 46 + i * 15, sub, size=10, fill=MUTED)


def field(x, y, w, h, title, sub=None, size=13):
    rect(x, y, w, h, rx=6, fill=FIELD_FILL, width=1.2)
    text(
        x + w / 2,
        y + h / 2 + (0 if sub else 5),
        title,
        size=size,
        anchor="middle",
        weight="bold",
    )
    if sub:
        text(x + w / 2, y + h / 2 + 17, sub, size=9, anchor="middle", fill=MUTED)


# ---------------------------------------------------------------------------
# Diagram parts
# ---------------------------------------------------------------------------


def draw_clock():
    """Buzzer K -> edge detector -> STEP; inverter -> PHASE = NOT STEP."""
    y = CLK_Y
    mid = y + CLK_H // 2

    block(BUZZ_X, y, BUZZ_W, CLK_H, "Bzučák K",
          ["oscilátor, NC v cívce", "perioda 5 taktů"])
    block(EDGE_X, y, EDGE_W, CLK_H, "Hranový detektor",
          ["1 pulz / perioda"], title_size=14)
    block(INV_X, y, INV_W, CLK_H, "Invertor", ["PHASE = NOT STEP"])

    line(BUZZ_X + BUZZ_W, mid, EDGE_X, mid, arrow=True)
    line(EDGE_X + EDGE_W, mid, INV_X, mid, arrow=True)

    # STEP is the edge-detector output; it also drives the sequencer ring.
    dot(STEP_X, mid)
    text(STEP_X + 6, mid - 8, "STEP", size=11, weight="bold")
    path(f"M {STEP_X} {mid} V 198 H {SEQ_CX} V {SEQ_Y}", arrow=True)

    # PHASE is the inverted STEP and gates the two-phase interlock.
    path(f"M {INV_X + INV_W} {mid} H {W - 33} V {INTERLOCK_CY} H {871 + 172}",
         arrow=True)
    text(870, mid - 8, "PHASE", size=11, weight="bold")
    text(1072, INTERLOCK_CY + 18, "PHASE", size=9, fill=MUTED)


def draw_sequencer():
    rect(LEFT_X, SEQ_Y, LEFT_W, SEQ_H, rx=10, fill=BLOCK_FILL)
    text(LEFT_X + 16, SEQ_Y + 28, "Sekvencer", size=18, weight="bold")
    text(LEFT_X + 16, SEQ_Y + 46, "one-hot kruh · master / slave",
         size=10, fill=MUTED)

    names = ["LDI", "ADD", "DEC", "JNZ", "OUT", "HLT"]
    cw, ch, gap = 76, 28, 10
    x0 = LEFT_X + (LEFT_W - (3 * cw + 2 * gap)) // 2
    for i, name in enumerate(names):
        row, col = divmod(i, 3)
        chip(x0 + col * (cw + gap), SEQ_Y + 58 + row * 36, cw, ch, name,
             size=12, bold=True)

    text(SEQ_CX, SEQ_Y + 150, "JNZ větev přes CZ", size=11,
         anchor="middle", fill=MUTED)
    text(SEQ_CX, SEQ_Y + 164, "K = stav, M = další stav", size=9,
         anchor="middle", fill=MUTED)

    line(SEQ_CX, SEQ_Y + SEQ_H, SEQ_CX, DEC_Y, arrow=True)
    text(SEQ_CX + 8, SEQ_Y + SEQ_H + 14, "stav", size=9, fill=MUTED)


def draw_decoder():
    rect(LEFT_X, DEC_Y, LEFT_W, DEC_H, rx=10, fill=BLOCK_FILL)
    text(LEFT_X + 16, DEC_Y + 26, "Dekodér", size=18, weight="bold")

    # Each decoded line leaves the box and runs to the datapath.
    for name, y in (("A_LOAD", 462), ("C_LOAD", 484),
                    ("ADD_EN", 506), ("DEC_EN", 528)):
        text(LEFT_X + 20, y, name, size=11)
        line(LEFT_X + 150, y - 4, DP_X, y - 4, width=1.2, arrow=True)

    # HALT stops the machine, so it feeds the output row instead.
    text(LEFT_X + 20, 550, "HALT", size=11)
    line(210, 546, 210, OUT_Y, width=1.2, arrow=True)


def draw_datapath():
    rect(DP_X, DP_Y, DP_W, DP_H, rx=10, fill=BLOCK_FILL)
    text(DP_X + 20, DP_Y + 26, "Datová cesta", size=18, weight="bold")

    field(680, 258, 363, 48, "4bitová sčítačka", "ripple carry")
    field(680, 324, 363, 44, "Stínový registr", "5 bitů: součet + přenos")
    field(680, 386, 172, 48, "Registr A", "4 bity")
    field(871, 386, 172, 48, "Registr C", "4 bity")
    field(680, 452, 172, 44, "Latch přenosu")
    field(871, 452, 172, 44, "Fázová závěrka E/W")

    # Adder -> shadow -> A/C, plus the shadow carry into the carry latch.
    line(860, 306, 860, 324, arrow=True)
    line(760, 368, 760, 386, arrow=True)
    line(960, 368, 960, 386, arrow=True)
    path("M 680 346 H 670 V 474 H 680", arrow=True)

    # Phase-W load gating from the interlock into the held registers.
    line(957, 452, 957, 434, arrow=True, dashed=True)
    path("M 871 468 H 861 V 410 H 852", arrow=True, dashed=True)
    text(880, 446, "LOAD", size=9, anchor="middle", fill=MUTED)


def draw_outputs():
    text(60, OUT_Y + 24, "Výstupy", size=11, fill=MUTED)
    for x, label in ((680, "A"), (810, "C"), (940, "OUT")):
        chip(x, OUT_Y, 110, OUT_H, label, size=14, bold=True)
        line(x + 55, DP_Y + DP_H, x + 55, OUT_Y, arrow=True)
    chip(150, OUT_Y, 120, OUT_H, "HALT", size=14, bold=True)


def draw_legend():
    x, y, w, h = 60, LEG_Y, 600, 120
    rect(x, y, w, h, rx=10, fill=LEGEND_FILL)
    text(x + 20, y + 26, "Legenda", size=14, weight="bold")
    cy = y + 56

    # Relay coil: a rectangle with terminals.
    line(90, cy, 108, cy, width=1.5)
    rect(108, cy - 11, 44, 22, rx=2, width=1.5)
    line(152, cy, 170, cy, width=1.5)
    text(130, cy + 5, "K", size=13, anchor="middle")
    text(130, y + 88, "cívka relé", size=11, anchor="middle", fill=MUTED)

    # NO contact: open lever.
    line(230, cy, 250, cy, width=1.5)
    line(266, cy, 286, cy, width=1.5)
    line(250, cy, 264, cy - 13, width=1.5)
    text(258, y + 88, "NO – spínací", size=11, anchor="middle", fill=MUTED)

    # NC contact: lever resting on the terminal.
    line(350, cy, 370, cy, width=1.5)
    line(386, cy, 406, cy, width=1.5)
    line(370, cy, 384, cy - 13, width=1.5)
    line(378, cy - 6, 389, cy - 17, width=1.5)
    text(378, y + 88, "NC – rozpínací", size=11, anchor="middle", fill=MUTED)

    text(460, y + 50, "NO sepne pod proudem,", size=10, fill=MUTED)
    text(460, y + 66, "NC sepne bez proudu.", size=10, fill=MUTED)


def draw_stats():
    x, y, w, h = 700, LEG_Y, 363, 120
    rect(x, y, w, h, rx=10, fill=LEGEND_FILL)
    text(x + 20, y + 24, "Souhrn", size=14, weight="bold")
    rows = (
        ("161 relé", True),
        ("perioda 5 taktů", False),
        ("18 period do HLT", False),
        ("3 * 5 = 15", False),
    )
    for i, (s, bold) in enumerate(rows):
        text(x + 20, y + 48 + i * 20, s, size=13,
             weight="bold" if bold else "normal")


# ---------------------------------------------------------------------------
# Assembly
# ---------------------------------------------------------------------------


def build():
    _parts.clear()
    _parts.append(
        f'<svg xmlns="{SVG_NS}" width="{W}" height="{H}" viewBox="0 0 {W} {H}">'
    )
    _parts.append("<title>Reléový počítač – blokové schéma</title>")
    _parts.append(
        '<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" '
        'markerWidth="6" markerHeight="6" orient="auto">'
        f'<path d="M 0 0 L 10 5 L 0 10 z" fill="{INK}"/></marker></defs>'
    )
    _parts.append(f'<rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>')

    text(60, 48, "Reléový počítač", size=26, weight="bold")
    text(60, 76, "bzučák taktuje celý stroj · 161 relé · perioda 5 taktů",
         size=14, fill=MUTED)

    draw_clock()
    draw_sequencer()
    draw_decoder()
    draw_datapath()
    draw_outputs()
    draw_legend()
    draw_stats()

    _parts.append("</svg>")
    return "\n".join(_parts)


def count_drawn(root):
    """Count visible elements, skipping <defs> and <title>."""
    total = 0
    stack = list(root)
    while stack:
        el = stack.pop()
        if el.tag == f"{{{SVG_NS}}}defs" or el.tag == f"{{{SVG_NS}}}title":
            continue
        total += 1
        stack.extend(list(el))
    return total


def _display_path(p):
    try:
        return p.resolve().relative_to(Path.cwd().resolve()).as_posix()
    except ValueError:
        return p.as_posix()


def main():
    data = build().encode("utf-8")
    OUT.write_bytes(data)
    print(f"WROTE {_display_path(OUT)}")
    print(f"SIZE {len(data)} bytes")

    root = ET.fromstring(data)
    assert root.tag == f"{{{SVG_NS}}}svg", f"unexpected root tag: {root.tag}"
    print(f"ELEMENTS {count_drawn(root)}")
    print("SVG OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
