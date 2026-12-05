#!/usr/bin/env python3
"""Generate a contact-level relay schematic of the 4-bit adder.

Every gate is drawn as a ladder: relay coils on the left (driven by the gate
inputs) and contact rungs on the right, with VCC/GND rails and named nodes.
Internal nodes are abbreviated (up1, dn1, mid, ...); the real node names are
in the exported netlist (``export_netlist.py``).

Output: relay_schematic.svg (A3 landscape), standard library only.
"""

import xml.etree.ElementTree as ET
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).with_name("relay_schematic.svg")

W, H = 1800, 1360
INK = "#151515"
MUTED = "#666666"
ACCENT = "#b45309"
GREEN = "#14603a"
LINE = "#cfc6b6"
BG = "#ffffff"

FONT = "'DejaVu Sans Mono', 'Consolas', 'Courier New', monospace"

_parts = []


def text(x, y, s, size=12, anchor="start", weight="normal", fill=INK):
    _parts.append(
        f'<text x="{x}" y="{y}" font-family="{FONT}" font-size="{size}" '
        f'font-weight="{weight}" text-anchor="{anchor}" fill="{fill}">{escape(s)}</text>'
    )


def line(x1, y1, x2, y2, width=1.6, color=INK, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    _parts.append(
        f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
        f'stroke-width="{width}"{d}/>'
    )


def rect(x, y, w, h, rx=3, fill="none", stroke=INK, width=1.6):
    _parts.append(
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" '
        f'fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>'
    )


def dot(x, y, color=INK):
    _parts.append(f'<circle cx="{x}" cy="{y}" r="2.4" fill="{color}"/>')


def coil(x, y, label, src, dst):
    """Vertical relay coil symbol centred at (x, y)."""
    rect(x - 8, y - 14, 16, 28, rx=3, fill="#fdf6ec", stroke=ACCENT)
    text(x, y + 4, label, size=11, anchor="middle", weight="bold", fill=ACCENT)
    line(x, y - 22, x, y - 14, color=ACCENT)
    line(x, y + 14, x, y + 22, color=ACCENT)
    text(x, y - 27, src, size=9, anchor="middle", fill=MUTED)
    text(x, y + 34, dst, size=9, anchor="middle", fill=MUTED)


def switch(x, y, relay, kind):
    """Horizontal NO/NC contact centred at x on the wire y.

    The lever is hinged on the left terminal.  NO rests open (lever up) and
    the pull closes it down onto the right terminal; NC rests closed (lever
    touching) and the pull deflects it down away.  The dashed arrow shows the
    movement when the relay is energized.
    """
    a, b = x - 18, x + 18
    dot(a, y)
    dot(b, y)
    if kind == "NO":
        lever_x, lever_y = b - 6, y - 9
        line(a, y, lever_x, lever_y)                      # lever up: open
        line(lever_x, lever_y, b, y, width=1, dash="2 2", color=MUTED)  # pull
        line(b, y, b - 5, y - 2, width=1.2, color=MUTED)  # arrow head
        line(b, y, b - 1, y - 6, width=1.2, color=MUTED)
    else:
        line(a, y, b, y)                                  # lever on: closed
        tip_x, tip_y = b - 6, y + 9
        line(b, y, tip_x, tip_y, width=1, dash="2 2", color=MUTED)  # deflect
        line(tip_x, tip_y, tip_x + 2, tip_y - 5, width=1.2, color=MUTED)
        line(tip_x, tip_y, tip_x + 5, tip_y - 1, width=1.2, color=MUTED)
    text(x, y - 16, f"{relay} {kind}", size=9, anchor="middle", fill=ACCENT)


def rung(x0, x1, y, elements):
    """Draw one rung. elements: (node, name) or (contact, relay, kind)."""
    widths = {"node": 58, "contact": 76, "c": 76}
    total = sum(widths[e[0]] for e in elements)
    scale = (x1 - x0) / total
    x = x0
    for e in elements:
        w = widths[e[0]] * scale
        if e[0] == "node":
            dot(x, y)
            text(x + 6, y + 4, e[1], size=10, fill=INK)
        else:
            line(x, y, x + w * 0.28, y)
            switch(x + w * 0.5, y, e[1], e[2])
            line(x + w * 0.72, y, x + w, y)
        x += w


# Gate definitions: coils (relay, source node) and contact rungs.
GATES = {
    "x1": {
        "title": "XOR 1",
        "coils": [("K1", "A"), ("K2", "B")],
        "out": "x",
        "rungs": [
            [("node", "VCC"), ("c", "K1", "NO"), ("node", "up1"), ("c", "K2", "NC"), ("node", "x")],
            [("node", "VCC"), ("c", "K1", "NC"), ("node", "up2"), ("c", "K2", "NO"), ("node", "x")],
            [("node", "x"), ("c", "K1", "NO"), ("node", "dn1"), ("c", "K2", "NO"), ("node", "GND")],
            [("node", "x"), ("c", "K1", "NC"), ("node", "dn2"), ("c", "K2", "NC"), ("node", "GND")],
        ],
    },
    "x2": {
        "title": "XOR 2",
        "coils": [("K1", "x"), ("K2", "cin")],
        "out": "S",
        "rungs": [
            [("node", "VCC"), ("c", "K1", "NO"), ("node", "up1"), ("c", "K2", "NC"), ("node", "S")],
            [("node", "VCC"), ("c", "K1", "NC"), ("node", "up2"), ("c", "K2", "NO"), ("node", "S")],
            [("node", "S"), ("c", "K1", "NO"), ("node", "dn1"), ("c", "K2", "NO"), ("node", "GND")],
            [("node", "S"), ("c", "K1", "NC"), ("node", "dn2"), ("c", "K2", "NC"), ("node", "GND")],
        ],
    },
    "and1": {
        "title": "AND 1",
        "coils": [("K1", "A"), ("K2", "B")],
        "out": "ab",
        "rungs": [
            [("node", "VCC"), ("c", "K1", "NO"), ("node", "mid"), ("c", "K2", "NO"), ("node", "ab")],
            [("node", "ab"), ("c", "K1", "NC"), ("node", "GND")],
            [("node", "ab"), ("c", "K2", "NC"), ("node", "GND")],
        ],
    },
    "and2": {
        "title": "AND 2",
        "coils": [("K1", "x"), ("K2", "cin")],
        "out": "xc",
        "rungs": [
            [("node", "VCC"), ("c", "K1", "NO"), ("node", "mid"), ("c", "K2", "NO"), ("node", "xc")],
            [("node", "xc"), ("c", "K1", "NC"), ("node", "GND")],
            [("node", "xc"), ("c", "K2", "NC"), ("node", "GND")],
        ],
    },
    "or": {
        "title": "OR",
        "coils": [("K1", "ab"), ("K2", "xc")],
        "out": "cout",
        "rungs": [
            [("node", "VCC"), ("c", "K1", "NO"), ("node", "cout")],
            [("node", "VCC"), ("c", "K2", "NO"), ("node", "cout")],
            [("node", "cout"), ("c", "K1", "NC"), ("node", "mid"), ("c", "K2", "NC"), ("node", "GND")],
        ],
    },
}

ORDER = ["x1", "x2", "and1", "and2", "or"]


def gate_block(x, y, w, h, i, key):
    spec = GATES[key]
    rect(x, y, w, h, rx=8, fill="#fcfaf6", stroke=LINE)
    text(x + 12, y + 20, f"{spec['title']}", size=13, weight="bold")
    text(x + w - 12, y + 20, f"b{i}.{key}", size=10, anchor="end", fill=MUTED)

    # coils on the left
    cx = x + 40
    for j, (relay, src) in enumerate(spec["coils"]):
        node = src
        if src == "A":
            node = f"A{i}"
        elif src == "B":
            node = f"B{i}"
        elif src == "cin":
            node = "Cin" if i == 0 else f"carry{i}"
        elif src == "x":
            node = f"x{i}"
        elif src == "ab":
            node = f"ab{i}"
        elif src == "xc":
            node = f"xc{i}"
        coil(cx + j * 52, y + 58, relay, node, "GND")

    # contact rungs on the right
    rx0 = x + 130
    rx1 = x + w - 16
    top = y + 46
    step = (h - 60) / len(spec["rungs"])
    for k, rung_elems in enumerate(spec["rungs"]):
        rung(rx0, rx1, top + k * step, rung_elems)


def draw():
    _parts.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
    _parts.append(f'<rect x="0" y="0" width="{W}" height="{H}" fill="{BG}"/>')

    text(40, 44, "Reléová 4bitová sčítačka – kontaktní schema", size=26, weight="bold")
    text(40, 68, "40 relé = 4 × (2× XOR + 2× AND + 1× OR) · každé hradlo = 2 relé · VCC nahoře, GND dole", size=13, fill=MUTED)
    text(40, 88, "Interní uzly jsou zkrácené (up1, dn1, mid); přesné názvy jsou v exportovaném netlistu. Přenosy mezi bity se propojují jménem.", size=11, fill=MUTED)

    col_w = 420
    gap = 20
    x0 = 40
    top = 110
    block_h = 232
    total_col_h = 20 + 5 * block_h + 12
    for i in range(4):
        cx = x0 + i * (col_w + gap)
        rect(cx, top, col_w, total_col_h, rx=10, fill="#ffffff", stroke=LINE)
        text(cx + 12, top + 16, f"BIT {i}", size=14, weight="bold", fill=ACCENT)
        text(cx + col_w - 12, top + 16, f"A{i} · B{i} · " + ("Cin" if i == 0 else f"carry{i}"), size=10, anchor="end", fill=MUTED)
        for j, key in enumerate(ORDER):
            gate_block(cx + 8, top + 26 + j * block_h, col_w - 16, block_h - 8, i, key)

    # carry chain summary
    y = top + total_col_h + 42
    text(40, y, "Řetěz přenosů:", size=12, weight="bold")
    text(160, y, "Cin → [FA 0] → carry1 → [FA 1] → carry2 → [FA 2] → carry3 → [FA 3] → Cout", size=12, fill=INK)
    text(40, y + 22, "Výstupy: S0..S3 z XOR 2, Cout z OR bitu 3. Každé relé má označení b<bit>.<hradlo>.K1/K2.", size=10, fill=MUTED)

    # legend
    lx, ly = 40, y + 70
    coil(lx + 10, ly - 4, "K", "vstup", "GND")
    text(lx + 40, ly, "cívka", size=10, fill=MUTED)
    switch(lx + 130, ly - 4, "K", "NO")
    text(lx + 160, ly, "NO: v klidu rozepnutý, přitažení sepne", size=10, fill=MUTED)
    switch(lx + 340, ly - 4, "K", "NC")
    text(lx + 370, ly, "NC: v klidu sepnutý, přitažení rozepne", size=10, fill=MUTED)
    text(lx + 640, ly, "● uzel (spojení vodičů) · čárkovaná šipka = pohyb při přitažení", size=10, fill=MUTED)

    _parts.append("</svg>")
    return "\n".join(_parts)


def count_elements(root):
    total = 0
    stack = list(root)
    while stack:
        el = stack.pop()
        total += 1
        stack.extend(list(el))
    return total


def main():
    data = draw().encode("utf-8")
    OUT.write_bytes(data)
    print(f"WROTE {OUT.name}")
    print(f"SIZE {len(data)} bytes")
    root = ET.fromstring(data)
    assert root.tag == "{http://www.w3.org/2000/svg}svg", root.tag
    print(f"ELEMENTS {count_elements(root)}")
    print("SVG OK")


if __name__ == "__main__":
    main()
