"""Render panel_layout.py as a 2D SVG: wall (dashed) with cutouts, PCB, top parts solid, bottom parts dashed."""
import os
here = os.path.dirname(os.path.abspath(__file__))
ns = {"__name__": "panel_layout_data"}
exec(open(os.path.join(here, "panel_layout.py")).read().split("\nif check_geometry():")[0], ns)
PL, GROMMETS, CUTOUTS, W, H = ns["PLACEMENTS"], ns["GROMMETS"], ns["CUTOUTS"], ns["BOARD_W"], ns["BOARD_H"]
GROMMET_D = ns["GROMMET_D"]

S = 7.0
OX, OY = 330, 110            # room on the left for the grommet and labels
def X(x): return OX + x * S
def Y(y): return OY + y * S
out = []
def add(s): out.append(s)

WALL = (-36, -14, W + 10, H + 14)   # wall outline shown around the assembly
svg_w, svg_h = int(X(WALL[2]) + 40), int(Y(WALL[3]) + 150)
add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" viewBox="0 0 {svg_w} {svg_h}" font-family="Helvetica, Arial, sans-serif" font-size="11">')
add(f'<rect width="{svg_w}" height="{svg_h}" fill="#fff"/>')
add('<defs><marker id="ah" markerWidth="8" markerHeight="8" refX="6" refY="3" orient="auto"><path d="M0,0 L6,3 L0,6 z" fill="#333"/></marker></defs>')
add(f'<text x="{X(WALL[0])}" y="30" font-size="18" font-weight="bold">Bulkhead panel rev3, PCB {W:.0f} x {H:.0f} mm, viewed from inside the chassis</text>')
add(f'<text x="{X(WALL[0])}" y="48" fill="#555">Dashed grey = chassis wall and its cutouts. Top-side parts (toward the wall) solid, bottom-side parts (toward the interior) dashed orange. Frame: PCB top-left = (0,0), y down.</text>')

# wall
add(f'<rect x="{X(WALL[0])}" y="{Y(WALL[1])}" width="{(WALL[2]-WALL[0])*S}" height="{(WALL[3]-WALL[1])*S}" fill="#f4f4f4" stroke="#888" stroke-dasharray="8,5"/>')
add(f'<text x="{X(WALL[0])+6}" y="{Y(WALL[1])+14}" fill="#666" font-size="10">chassis wall (inner face)</text>')

# grid on the PCB
for gx in range(0, int(W) + 1, 10):
    add(f'<line x1="{X(gx)}" y1="{Y(0)}" x2="{X(gx)}" y2="{Y(H)}" stroke="#e6e6e6"/>')
    add(f'<text x="{X(gx)}" y="{Y(H)+13}" fill="#999" font-size="9" text-anchor="middle">{gx}</text>')
for gy in range(0, int(H) + 1, 10):
    add(f'<line x1="{X(0)}" y1="{Y(gy)}" x2="{X(W)}" y2="{Y(gy)}" stroke="#e6e6e6"/>')
    add(f'<text x="{X(0)-6}" y="{Y(gy)+3}" fill="#999" font-size="9" text-anchor="end">{gy}</text>')

# cutouts (wall) for the top-side headers
for ref, cw, ch, dy in CUTOUTS:
    p = next(q for q in PL if q["ref"] == ref)
    add(f'<rect x="{X(p["x"]-cw/2)}" y="{Y(p["y"]+dy-ch/2)}" width="{cw*S}" height="{ch*S}" fill="#fff" stroke="#888" stroke-dasharray="4,3"/>')

# PCB outline
add(f'<rect x="{X(0)}" y="{Y(0)}" width="{W*S}" height="{H*S}" fill="none" stroke="#000" stroke-width="2"/>')

FILL = {"J_24V_EXT": "#ffe082", "J_CAN": "#ffd54f"}
for p in sorted(PL, key=lambda p: p["side"] == "bottom"):
    w, h, dx, dy = p["body"]
    x0, y0 = X(p["x"] + dx - w / 2), Y(p["y"] + dy - h / 2)
    top = p["side"] == "top"
    if p["ref"].startswith("MH"):
        add(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{3.2*S/2}" fill="#fff" stroke="#000"/>')
        add(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{6*S/2}" fill="none" stroke="#000" stroke-dasharray="2,2"/>')
        add(f'<text x="{X(p["x"])}" y="{Y(p["y"])-14}" text-anchor="middle" font-size="9">{p["ref"]}</text>')
        continue
    stroke = "#1a237e" if top else "#e65100"
    fill = ("#ffe082" if "24V" in p["ref"] else "#ffd54f") if top else "none"
    dash = "" if top else ' stroke-dasharray="5,3"'
    add(f'<rect x="{x0}" y="{y0}" width="{w*S}" height="{h*S}" rx="3" fill="{fill}" stroke="{stroke}" stroke-width="1.5"{dash}/>')
    for pw, ph, pdx, pdy in p["pads"]:
        add(f'<rect x="{X(p["x"]+pdx-pw/2)}" y="{Y(p["y"]+pdy-ph/2)}" width="{pw*S}" height="{ph*S}" fill="#b0bec5" stroke="#546e7a" stroke-width="0.8"/>')
    ly = Y(p["y"] + dy) + (4 if top else 18)
    add(f'<text x="{X(p["x"])}" y="{ly}" text-anchor="middle" font-size="9" font-weight="bold" fill="{"#000" if top else "#e65100"}">{p["ref"]}</text>')
    if not top and p["ref"].startswith("J_"):   # wire exit arrow toward the lower edge
        add(f'<line x1="{X(p["x"])}" y1="{Y(p["y"]+dy+h/2)}" x2="{X(p["x"])}" y2="{Y(H-1)}" stroke="#e65100" stroke-width="1.2" marker-end="url(#ah)"/>')

# 48V grommet in the wall
for ref, (gx, gy) in GROMMETS.items():
    add(f'<circle cx="{X(gx)}" cy="{Y(gy)}" r="{GROMMET_D*S/2}" fill="#fff" stroke="#888" stroke-dasharray="4,3"/>')
    add(f'<circle cx="{X(gx)}" cy="{Y(gy)}" r="{(GROMMET_D-3)*S/2}" fill="#444" stroke="#000"/>')
    add(f'<circle cx="{X(gx-3)}" cy="{Y(gy)}" r="{3*S}" fill="#c62828" stroke="#000"/>')
    add(f'<circle cx="{X(gx+3)}" cy="{Y(gy)}" r="{3*S}" fill="#212121" stroke="#000"/>')
    add(f'<text x="{X(gx)}" y="{Y(gy)+GROMMET_D*S/2+13}" text-anchor="middle" font-size="9" font-weight="bold" fill="#000">{ref}</text>')
    add(f'<text x="{X(gx)}" y="{Y(gy)+GROMMET_D*S/2+24}" text-anchor="middle" font-size="8" fill="#555">Ø{GROMMET_D:.0f} hole, rubber grommet</text>')
gx0 = GROMMETS["GROMMET_48V"][0]
add(f'<text x="{X(gx0)}" y="{Y(-9)}" text-anchor="middle" font-size="9" fill="#555">48V: one 8AWG pair (red +48V, black GND)</text>')
add(f'<text x="{X(gx0)}" y="{Y(-9)+11}" text-anchor="middle" font-size="9" fill="#555">outside: from the capacitor bank terminals</text>')
add(f'<text x="{X(gx0)}" y="{Y(-9)+22}" text-anchor="middle" font-size="9" fill="#555">inside: to PDB1 lugs, then PDB1 -> PDB2</text>')

# edge annotations
add(f'<text x="{X(W/2)}" y="{Y(-5)}" text-anchor="middle" font-weight="bold">External side: 5.08 mm pluggable terminal blocks protrude through the wall cutouts (24V 2P, CAN1..3 3P, 20 mm pitch)</text>')
add(f'<text x="{X(W/2)}" y="{Y(H)+30}" text-anchor="middle" font-weight="bold">Internal side: right-angle headers, cables exit toward this edge (XH2.54 2P 24V to IMU, 1.25 mm 4P CAN to PDB1 / PDB2 / IMU)</text>')
add(f'<text x="{X(W/2)}" y="{Y(H)+44}" text-anchor="middle" font-size="10" fill="#555">CAN pin order (panel and PDB): 1 CAN_L, 2 CAN_H, 3 GND, 4 N/A. R_GND3 = single bond CAN3 GND to 24V GND. No copper pour, no terminators.</text>')

# legend
lx, ly = X(WALL[0]), Y(WALL[3]) + 70
items = [("#ffd54f", "#1a237e", "", "Vertical terminal block, top (wall side)"), ("none", "#e65100", "5,3", "Right-angle header, bottom (interior)"),
         ("#b0bec5", "#546e7a", "", "THT pads (both faces)"), ("#fff", "#888", "4,3", "Wall cutout")]
for i, (f, s, d, t) in enumerate(items):
    cx = lx + i * 230
    dash = f' stroke-dasharray="{d}"' if d else ""
    add(f'<rect x="{cx}" y="{ly-9}" width="16" height="11" fill="{f}" stroke="{s}"{dash}/>')
    add(f'<text x="{cx+22}" y="{ly}" font-size="10">{t}</text>')
add('</svg>')
dst = os.path.join(here, "panel_layout.svg")
open(dst, "w").write("\n".join(out))
print("wrote", dst, f"{svg_w}x{svg_h}")
