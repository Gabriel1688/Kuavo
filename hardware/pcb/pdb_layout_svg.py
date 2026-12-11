"""Render pdb_layout.py's placement data as a 2D SVG (top view, bottom-side parts dashed)."""
import os, sys

here = os.path.dirname(os.path.abspath(__file__))
ns = {"__name__": "pdb_layout_data"}
src = open(os.path.join(here, "pdb_layout.py")).read().split("\nif check_geometry():")[0]
exec(src, ns)
PL, PWR_VIAS, GND_VIAS, ZONES = ns["PLACEMENTS"], ns["PWR_VIAS"], ns["GND_VIAS"], ns["ZONES"]
W, H = ns["BOARD_W"], ns["BOARD_H"]

S = 7.0                      # px per mm
OX, OY = 110, 70             # board origin offset (room for edge labels)
def X(x): return OX + x * S
def Y(y): return OY + y * S

out = []
def add(s): out.append(s)

svg_w, svg_h = int(X(W) + 160), int(Y(H) + 140)
add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" viewBox="0 0 {svg_w} {svg_h}" '
    f'font-family="Helvetica, Arial, sans-serif" font-size="11">')
add(f'<rect width="{svg_w}" height="{svg_h}" fill="#ffffff"/>')
add(f'<text x="{OX}" y="30" font-size="18" font-weight="bold">PDB rev7, {W:.0f} x {H:.0f} mm, top view (front parts solid, back parts dashed)</text>')
add(f'<text x="{OX}" y="48" fill="#555">1 grid = 10 mm. Pads are through-hole and exist on both faces. GND copper fills both layers everywhere outside the +48V strip.</text>')

# grid
for gx in range(0, int(W) + 1, 10):
    add(f'<line x1="{X(gx)}" y1="{Y(0)}" x2="{X(gx)}" y2="{Y(H)}" stroke="#eee"/>')
    add(f'<text x="{X(gx)}" y="{Y(H)+14}" fill="#999" font-size="9" text-anchor="middle">{gx}</text>')
for gy in range(0, int(H) + 1, 10):
    add(f'<line x1="{X(0)}" y1="{Y(gy)}" x2="{X(W)}" y2="{Y(gy)}" stroke="#eee"/>')
    add(f'<text x="{X(0)-6}" y="{Y(gy)+3}" fill="#999" font-size="9" text-anchor="end">{gy}</text>')

# zones (front layer): +48V strip
for net, layer, prio, poly in ZONES:
    if layer != "F.Cu":
        continue
    pts = " ".join(f"{X(x)},{Y(y)}" for x, y in poly)
    col = "#f6c9c0" if net == "+48V" else "#dfe8df"
    add(f'<polygon points="{pts}" fill="{col}" stroke="none" opacity="0.9"/>')
add(f'<text x="{X(36)}" y="{Y(5.3)}" fill="#8a2d1d" font-weight="bold" font-size="10">+48V bus strip (both layers)</text>')
add(f'<text x="{X(10)}" y="{Y(29)}" fill="#8a2d1d" font-size="10">+48V</text>')

# board outline
add(f'<rect x="{X(0)}" y="{Y(0)}" width="{W*S}" height="{H*S}" fill="none" stroke="#000" stroke-width="2"/>')

# vias
for vx, vy in PWR_VIAS:
    add(f'<circle cx="{X(vx)}" cy="{Y(vy)}" r="2.5" fill="#c0392b"/>')
for vx, vy in GND_VIAS:
    add(f'<circle cx="{X(vx)}" cy="{Y(vy)}" r="2.5" fill="#2e7d32"/>')

def kind(ref):
    for k in ("J_IN", "LED", "TP", "R_GND", "H", "C", "F", "D", "R", "J"):
        if ref.startswith(k):
            return k
    return "?"

FILL = {"J_IN": "#ffe082", "C": "#bbdefb", "F": "#ffccbc", "D": "#d1c4e9", "LED": "#c8e6c9",
        "R": "#e0e0e0", "R_GND": "#e0e0e0", "TP": "#fff59d", "H": "#ffffff", "J": "#ffe082"}

# parts: draw bottom first so top parts overlay
for p in sorted(PL, key=lambda p: p["side"] == "bottom"):
    w, h, dx, dy = p["body"]
    x0, y0 = X(p["x"] + dx - w / 2), Y(p["y"] + dy - h / 2)
    k = kind(p["ref"])
    top = p["side"] == "top"
    stroke = "#1a237e" if top else "#e65100"
    dash = "" if top else ' stroke-dasharray="5,3"'
    fill = FILL.get(k, "#eee") if top else "none"
    if k == "F" and top:
        fill = "#ffccbc"
    if k == "H":
        add(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{3.2*S/2}" fill="#fff" stroke="#000"/>')
        add(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{6*S/2}" fill="none" stroke="#000" stroke-dasharray="2,2"/>')
    elif k == "C":
        add(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{8*S}" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
    else:
        op = ' fill-opacity="0.55"' if k == "F" and top else ""
        add(f'<rect x="{x0}" y="{y0}" width="{w*S}" height="{h*S}" rx="3" fill="{fill}" stroke="{stroke}" stroke-width="1.5"{dash}{op}/>')
    for pw, ph, pdx, pdy in p["pads"]:
        px0, py0 = X(p["x"] + pdx - pw / 2), Y(p["y"] + pdy - ph / 2)
        add(f'<rect x="{px0}" y="{py0}" width="{pw*S}" height="{ph*S}" fill="#b0bec5" stroke="#546e7a" stroke-width="0.8" opacity="0.9"/>')
    # label
    lx, ly = X(p["x"]), Y(p["y"]) + 4
    if k == "F":
        ly = Y(p["y"] + 12.5)
    if k == "D":
        ly = Y(p["y"] + 4)
    if k == "J" and p["ref"] in ("J1", "J2", "J3", "J4", "J5"):
        ly = Y(p["y"] + 5)
    label = p["ref"]
    fs = 9 if k in ("LED", "R", "TP", "D") else 10
    col = "#000" if top else "#e65100"
    add(f'<text x="{lx}" y="{ly}" text-anchor="middle" font-size="{fs}" fill="{col}" font-weight="bold">{label}</text>')

# interface annotations
def arrow(x1, y1, x2, y2):
    add(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="#333" stroke-width="1.2" marker-end="url(#ah)"/>')
add('<defs><marker id="ah" markerWidth="8" markerHeight="8" refX="6" refY="3" orient="auto">'
    '<path d="M0,0 L6,3 L0,6 z" fill="#333"/></marker></defs>')

# left: 48V input
add(f'<text x="{X(0)-8}" y="{Y(16)-14}" text-anchor="end" font-weight="bold">+48V IN</text>')
add(f'<text x="{X(0)-8}" y="{Y(16)-2}" text-anchor="end" font-size="10">M5 lug, 8AWG from</text>')
add(f'<text x="{X(0)-8}" y="{Y(16)+10}" text-anchor="end" font-size="10">60A fuse / R4850G2</text>')
arrow(X(0) - 6, Y(16), X(6), Y(16))
add(f'<text x="{X(0)-8}" y="{Y(57)-2}" text-anchor="end" font-weight="bold">GND IN</text>')
add(f'<text x="{X(0)-8}" y="{Y(57)+10}" text-anchor="end" font-size="10">M5 lug, 8AWG</text>')
arrow(X(0) - 6, Y(57), X(3), Y(57))

# bottom: XT30 outputs
add(f'<text x="{X(60)}" y="{Y(H)+34}" text-anchor="middle" font-weight="bold">XT30PW-M outputs to motors, 48V / 15A fused, plug faces this edge</text>')
for n, x in enumerate(ns["CH_X"], 1):
    side = "front" if n % 2 else "back"
    name = f"CH{n}"
    add(f'<text x="{X(x)}" y="{Y(H)+50}" text-anchor="middle" font-size="9" fill="{"#1a237e" if n%2 else "#e65100"}">{name}</text>')
    add(f'<text x="{X(x)}" y="{Y(H)+61}" text-anchor="middle" font-size="9" fill="{"#1a237e" if n%2 else "#e65100"}">{side}</text>')

# right: CAN
add(f'<text x="{X(W)+8}" y="{Y(0)+4}" font-weight="bold">CAN hub</text>')
add(f'<text x="{X(W)+8}" y="{Y(0)+16}" font-size="10">{len(ns["CAN_Y"])} x 1.25 mm 4-pin</text>')
add(f'<text x="{X(W)+8}" y="{Y(0)+28}" font-size="10">plug faces this edge</text>')
for i, y in enumerate(ns["CAN_Y"], 1):
    add(f'<text x="{X(W)+8}" y="{Y(y)+3}" font-size="9">#{i}{"  (gateway)" if i == len(ns["CAN_Y"]) else ""}</text>')
    arrow(X(W) + 4, Y(y), X(W) - 2, Y(y))
add(f'<text x="{X(W)+8}" y="{Y(H)-2}" font-size="9" fill="#555">terminators off-board:</text>')
add(f'<text x="{X(W)+8}" y="{Y(H)+9}" font-size="9" fill="#555">farthest motor + gateway</text>')

# column notes
add(f'<text x="{X(60)}" y="{Y(H)+76}" text-anchor="middle" font-size="10" fill="#555">Each column: fuse in Littelfuse 122 clips (legs at y12.4/20.0 and y39.0/46.6, 7.62 mm pairs) with its TVS on the opposite face 6 mm left of the column; XT30PW-M pins at y54.5, pegs at y64.5, housing overhangs the edge.</text>')

# legend
lx, ly = X(0), Y(H) + 95
items = [("#ffccbc", "#1a237e", "", "Fuse 6.35x32 clips, front"), ("none", "#e65100", "5,3", "Fuse, back"),
         ("#d1c4e9", "#1a237e", "", "TVS 1.5KE56CA, front"), ("none", "#e65100", "5,3", "TVS, back"),
         ("#ffe082", "#1a237e", "", "Connector / lug, front"), ("none", "#e65100", "5,3", "XT30, back"),
         ("#c8e6c9", "#1a237e", "", "LED1 bus-live / bleed"), ("#e0e0e0", "#1a237e", "", "Resistor (vertical)"),
         ("#bbdefb", "#1a237e", "", "1000uF 63V cap"), ("#fff59d", "#1a237e", "", "Test pin")]
for i, (f, s, d, t) in enumerate(items):
    cx = lx + (i % 5) * 180
    cy = ly + (i // 5) * 18
    dash = f' stroke-dasharray="{d}"' if d else ""
    add(f'<rect x="{cx}" y="{cy-9}" width="16" height="11" fill="{f}" stroke="{s}"{dash}/>')
    add(f'<text x="{cx+22}" y="{cy}" font-size="10">{t}</text>')
add(f'<circle cx="{lx+2*180+8}" cy="{ly+36}" r="3" fill="#c0392b"/><text x="{lx+2*180+22}" y="{ly+40}" font-size="10">+48V stitching via</text>')
add(f'<circle cx="{lx+3*180+8}" cy="{ly+36}" r="3" fill="#2e7d32"/><text x="{lx+3*180+22}" y="{ly+40}" font-size="10">GND stitching via</text>')
add(f'<rect x="{lx+8}" y="{ly+30}" width="16" height="11" fill="#b0bec5" stroke="#546e7a"/><text x="{lx+30}" y="{ly+40}" font-size="10">THT pad (both faces)</text>')
add(f'<circle cx="{lx+180+8}" cy="{ly+36}" r="5" fill="#fff" stroke="#000"/><text x="{lx+180+22}" y="{ly+40}" font-size="10">M3 mounting hole</text>')
add('</svg>')

dst = os.path.join(here, "pdb_layout.svg")
open(dst, "w").write("\n".join(out))
print("wrote", dst, f"{svg_w}x{svg_h}")
