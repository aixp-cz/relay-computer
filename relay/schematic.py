#!/usr/bin/env python3
"""Generate schematic.svg: a gate-level drawing of the 4-bit relay adder.

Only the Python standard library is used.  The layout is a small table of
constants; every coordinate below is derived from it, so the drawing stays
aligned when a size is changed.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).with_name("schematic.svg")

# A4 landscape at 96 dpi.
W, H = 1123, 794

FONT = "'DejaVu Sans Mono', 'Consolas', 'Courier New', monospace"
INK = "#111111"
MUTED = "#555555"
BLOCK_FILL = "#f4f7fb"

SVG_NS = "http://www.w3.org/2000/svg"

# ---------------------------------------------------------------------------
# Layout table
# ---------------------------------------------------------------------------

BLOCK_X = 300          # left edge of the FA blocks
BLOCK_W = 360
BLOCK_H = 104
GAP = 36               # vertical space between blocks
TOPS = [120 + i * (BLOCK_H + GAP) for i in range(4)]

CARRY_X = BLOCK_X + 50  # x of the vertical carry chain
A_OFF, B_OFF, S_OFF = 36, 72, 54  # offsets of A/B/S pins inside a block
LABEL_X = BLOCK_X - 62  # right edge of the input labels
STUB = 56              # input stub length
OUT_STUB = 60          # output stub length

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


def path(d, width=2, color=INK, arrow=False):
    marker = ' marker-end="url(#arrow)"' if arrow else ""
    _parts.append(
        f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
        f'stroke-linejoin="round"{marker}/>'
    )


def rect(x, y, w, h, rx=8, fill="none", stroke=INK, width=2):
    _parts.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" '
        f'fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>'
    )


# ---------------------------------------------------------------------------
# Diagram parts
# ---------------------------------------------------------------------------


def draw_block(i, top):
    rect(BLOCK_X, top, BLOCK_W, BLOCK_H, rx=10, fill=BLOCK_FILL)
    cx = BLOCK_X + BLOCK_W // 2
    text(cx, top + 28, f"FA {i}", size=20, anchor="middle", weight="bold")
    text(cx, top + 54, "2x XOR   2x AND   1x OR", size=13, anchor="middle")
    text(cx, top + 78, "10 relé", size=13, anchor="middle", fill=MUTED)


def draw_inputs(i, top):
    for name, off in ((f"A{i}", A_OFF), (f"B{i}", B_OFF)):
        y = top + off
        text(LABEL_X, y + 5, name, size=15, anchor="end")
        line(BLOCK_X - STUB, y, BLOCK_X, y, arrow=True)


def draw_output(i, top):
    y = top + S_OFF
    line(BLOCK_X + BLOCK_W, y, BLOCK_X + BLOCK_W + OUT_STUB, y, arrow=True)
    text(BLOCK_X + BLOCK_W + OUT_STUB + 10, y + 5, f"S{i}", size=15)


def draw_carry_chain():
    # Cin enters FA 0 from the left, then turns down into the block.
    y_in = 100
    text(LABEL_X, y_in + 5, "Cin", size=15, anchor="end")
    path(f"M {BLOCK_X - STUB} {y_in} H {CARRY_X} V {TOPS[0]}", arrow=True)

    # Carry out of one block into the top of the next one.
    for i in range(3):
        y_from = TOPS[i] + BLOCK_H
        y_to = TOPS[i + 1]
        line(CARRY_X, y_from, CARRY_X, y_to, arrow=True)
        text(
            CARRY_X - 12,
            (y_from + y_to) // 2 + 5,
            f"c{i + 1}",
            size=12,
            anchor="end",
            fill=MUTED,
        )

    # Carry out of FA 3 is Cout; route it below the stack to the right side.
    y_cout = TOPS[3] + BLOCK_H + 26
    path(
        f"M {CARRY_X} {TOPS[3] + BLOCK_H} V {y_cout} "
        f"H {BLOCK_X + BLOCK_W + OUT_STUB}",
        arrow=True,
    )
    text(BLOCK_X + BLOCK_W + OUT_STUB + 10, y_cout + 5, "Cout", size=15)


def draw_legend():
    x, y, w, h = 60, 688, 1000, 92
    rect(x, y, w, h, rx=10, fill="#fbfbfb")
    text(x + 20, y + 26, "Legenda", size=14, weight="bold")

    cy = y + 52
    # Relay coil: a rectangle with terminals.
    line(112, cy, 130, cy)
    rect(130, cy - 11, 46, 22, rx=2)
    line(176, cy, 194, cy)
    text(153, cy + 5, "K", size=14, anchor="middle")
    text(153, y + 82, "cívka", size=12, anchor="middle", fill=MUTED)

    # NO contact: two terminals with an open lever.
    line(240, cy, 262, cy)
    line(278, cy, 300, cy)
    line(262, cy, 277, cy - 13)
    text(270, y + 82, "spínací kontakt (NO)", size=12, anchor="middle", fill=MUTED)

    # Note about how the gates are built.
    text(420, y + 42, "Každé hradlo je sestaveno z kontaktů relé.", size=13)
    text(420, y + 66, "NO sepne pod proudem, NC sepne bez proudu.", size=12, fill=MUTED)


# ---------------------------------------------------------------------------
# Assembly
# ---------------------------------------------------------------------------


def build():
    _parts.clear()
    _parts.append(
        f'<svg xmlns="{SVG_NS}" width="{W}" height="{H}" viewBox="0 0 {W} {H}">'
    )
    _parts.append("<title>Reléový 4bitový sčítač</title>")
    _parts.append(
        '<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" '
        'markerWidth="6" markerHeight="6" orient="auto">'
        f'<path d="M 0 0 L 10 5 L 0 10 z" fill="{INK}"/></marker></defs>'
    )
    _parts.append(f'<rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>')

    text(60, 48, "Reléový 4bitový sčítač", size=26, weight="bold")
    text(60, 76, "40 relé = 4 x (2x XOR + 2x AND + 1x OR)", size=15, fill=MUTED)

    for i, top in enumerate(TOPS):
        draw_block(i, top)
        draw_inputs(i, top)
        draw_output(i, top)
    draw_carry_chain()
    draw_legend()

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
