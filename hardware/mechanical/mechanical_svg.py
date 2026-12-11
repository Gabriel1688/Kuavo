"""Mechanical drawings for the 48V distribution hardware: mechanical_pdb.svg (PDB board, mounting
holes, lug holes, connector edges, heights) and mechanical_panel.svg (chassis wall machining for the
bulkhead panel). Positions come from ../pcb/pdb_layout.py and ../pcb/panel_layout.py so the drawings cannot drift
from the boards. Run from this folder: python3 -I mechanical_svg.py && rsvg-convert -f pdf -o mechanical.pdf mechanical_pdb.svg mechanical_panel.svg
"""
import os

here = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(here, "..", "pcb")            # hardware/pcb/<board>_layout.py

def load(name):
    ns = {"__name__": name + "_data"}
    src = open(os.path.join(PCB, name + ".py")).read().split("\nif check_geometry():")[0]
    exec(src, ns)
    return ns

pdb, panel = load("pdb_layout"), load("panel_layout")

S = 7.0            # px per mm
STROKE, DIM, NOTE, HOLE_C = "#000", "#1f4e9a", "#444", "#c0392b"

class Draw:
    def __init__(self, w_mm, h_mm, ox, oy, extra_w=0, extra_h=0):
        self.ox, self.oy = ox, oy
        self.w, self.h = int(ox + w_mm * S + extra_w), int(oy + h_mm * S + extra_h)
        self.out = []
    def X(self, x): return self.ox + x * S
    def Y(self, y): return self.oy + y * S
    def add(self, s): self.out.append(s)
    def text(self, x, y, s, size=11, color=STROKE, anchor="start", bold=False, px=False):
        w = ' font-weight="bold"' if bold else ""
        xx, yy = (x, y) if px else (self.X(x), self.Y(y))
        self.add(f'<text x="{xx:.1f}" y="{yy:.1f}" font-size="{size}" fill="{color}" text-anchor="{anchor}"{w}>{s}</text>')
    def rect(self, x, y, w, h, stroke=STROKE, fill="none", dash=None, sw=1):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<rect x="{self.X(x):.1f}" y="{self.Y(y):.1f}" width="{w*S:.1f}" height="{h*S:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
    def circle(self, x, y, d, stroke=STROKE, fill="none", dash=None, sw=1):
        dd = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<circle cx="{self.X(x):.1f}" cy="{self.Y(y):.1f}" r="{d/2*S:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{dd}/>')
    def line(self, x1, y1, x2, y2, stroke=STROKE, dash=None, sw=1):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<line x1="{self.X(x1):.1f}" y1="{self.Y(y1):.1f}" x2="{self.X(x2):.1f}" y2="{self.Y(y2):.1f}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
    def hole(self, x, y, drill, pad=None, label=None, lx=0, ly=0, size=10):
        """Centre cross, drill circle, optional pad circle, label."""
        if pad:
            self.circle(x, y, pad, stroke="#999")
        self.circle(x, y, drill, stroke=HOLE_C, sw=1.5)
        c = max(drill, 1.5)
        self.line(x - c, y, x + c, y, stroke=HOLE_C, sw=0.7)
        self.line(x, y - c, x, y + c, stroke=HOLE_C, sw=0.7)
        if label:
            self.text(x + lx, y + ly, label, size=size, color=HOLE_C, bold=True)
    def dim_h(self, x1, x2, y, label, above=True, color=DIM):
        """Horizontal dimension between x1 and x2 at height y (mm)."""
        X1, X2, Y = self.X(x1), self.X(x2), self.Y(y)
        self.add(f'<line x1="{X1:.1f}" y1="{Y:.1f}" x2="{X2:.1f}" y2="{Y:.1f}" stroke="{color}" marker-start="url(#as)" marker-end="url(#ae)"/>')
        self.add(f'<text x="{(X1+X2)/2:.1f}" y="{Y - 4 if above else Y + 12:.1f}" font-size="10" fill="{color}" text-anchor="middle">{label}</text>')
    def dim_v(self, y1, y2, x, label, left=True, color=DIM):
        X, Y1, Y2 = self.X(x), self.Y(y1), self.Y(y2)
        self.add(f'<line x1="{X:.1f}" y1="{Y1:.1f}" x2="{X:.1f}" y2="{Y2:.1f}" stroke="{color}" marker-start="url(#as)" marker-end="url(#ae)"/>')
        xx = X - 4 if left else X + 4
        self.add(f'<text x="{xx:.1f}" y="{(Y1+Y2)/2:.1f}" font-size="10" fill="{color}" text-anchor="{"end" if left else "start"}" dominant-baseline="middle">{label}</text>')
    def ext(self, x1, y1, x2, y2, color=DIM):
        self.line(x1, y1, x2, y2, stroke=color, sw=0.6, dash="2,2")
    def save(self, path, title, subtitle):
        head = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" viewBox="0 0 {self.w} {self.h}" font-family="Helvetica, Arial, sans-serif" font-size="11">',
                f'<defs><marker id="ae" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 z" fill="{DIM}"/></marker>'
                f'<marker id="as" markerWidth="8" markerHeight="8" refX="1" refY="4" orient="auto"><path d="M8,1 L1,4 L8,7 z" fill="{DIM}"/></marker></defs>',
                f'<rect width="{self.w}" height="{self.h}" fill="#fff"/>',
                f'<text x="20" y="28" font-size="18" font-weight="bold">{title}</text>',
                f'<text x="20" y="46" fill="{NOTE}">{subtitle}</text>']
        open(path, "w").write("\n".join(head + self.out + ["</svg>"]))
        print("wrote", path)

# ---------------------------------------------------------------- PDB ---------------------------------------------
W, H = pdb["BOARD_W"], pdb["BOARD_H"]
PL = {p["ref"]: p for p in pdb["PLACEMENTS"]}
d = Draw(W, H, 150, 135, extra_w=260, extra_h=250)

# board outline and grid
for gx in range(0, int(W) + 1, 10):
    d.line(gx, 0, gx, H, stroke="#eee")
    d.text(gx, H + 2.2, str(gx), size=8, color="#999", anchor="middle")
for gy in range(0, int(H) + 1, 10):
    d.line(0, gy, W, gy, stroke="#eee")
    d.text(-1.2, gy + 0.5, str(gy), size=8, color="#999", anchor="end")
d.rect(0, 0, W, H, sw=2)

# component envelopes: front solid, back dashed (body = (w, h, dx, dy) in the board frame)
for p in pdb["PLACEMENTS"]:
    w, h, dx, dy = p["body"]
    if p["ref"].startswith("H") or p["ref"].startswith("J_IN"):
        continue
    dash = None if p["side"] == "top" else "4,3"
    col = "#333" if p["side"] == "top" else "#777"
    if p["ref"] in ("C1", "C2"):
        d.circle(p["x"] + dx, p["y"] + dy, 16.0, stroke=col, dash=dash)
    else:
        d.rect(p["x"] + dx - w / 2, p["y"] + dy - h / 2, w, h, stroke=col, dash=dash)
    if p["ref"][0] in "FJCD" or p["ref"] in ("LED1",):
        d.text(p["x"] + dx, p["y"] + dy + 0.4, p["ref"], size=8, color=col, anchor="middle")

# holes: M3 and M5 lugs
holes = [(r, PL[r]["x"], PL[r]["y"]) for r in ("H1", "H2", "H3", "H4")]
for r, x, y in holes:
    left = x > W - 20
    d.hole(x, y, 3.2, pad=6.4, label=f"{r} ({x:g}, {y:g})", lx=(4.5 if left else 4), ly=(-2.2 if left else -4))
for r, x, y, lab in (("J_IN_POS", PL["J_IN_POS"]["x"], PL["J_IN_POS"]["y"], "+48V lug"), ("J_IN_NEG", PL["J_IN_NEG"]["x"], PL["J_IN_NEG"]["y"], "GND lug")):
    d.hole(x, y, 5.3, pad=10.6, label=f"{lab} ({x:g}, {y:g})", lx=6.5, ly=1.5)

# overall dimensions
d.dim_h(0, W, -9, f"{W:g}")
d.dim_v(0, H, -14, f"{H:g}")
d.ext(0, 0, 0, -10); d.ext(W, 0, W, -10); d.ext(0, 0, -15, 0); d.ext(0, H, -15, H)
# mounting hole dimensions from the top-left corner (x along the top, y along the left)
for r, x, y in holes:
    pass
d.dim_h(0, 5, -4, "5", above=False); d.dim_h(0, 92, -4, "92")
d.dim_h(0, 107.5, H + 7, "107.5", above=False)
d.dim_v(0, 5, -5, "5", left=False); d.dim_v(0, 6, -9, "6"); d.dim_v(0, 38, -5, "38", left=False)
d.dim_v(0, 63.5, W + 14, "63.5", left=False)
d.ext(92, 6, 92, -5); d.ext(107.5, 63.5, 107.5, H + 8); d.ext(5, 38, -6, 38); d.ext(107.5, 63.5, W + 15, 63.5)
# lug dimensions
d.dim_h(0, 13, 23, "13", above=False); d.dim_v(0, 16, 19.8, "16")
d.dim_h(0, 9.5, 62, "9.5", above=False); d.dim_v(0, 57, 4, "57", left=False)
# channel pitch and connector edges
cols = pdb["CH_X"]
d.dim_h(cols[0], cols[1], 61.5, f"{cols[1]-cols[0]:g} pitch")
d.dim_h(cols[0], cols[-1], 2.0, f"{cols[-1]-cols[0]:g} (CH1 to CH5 centres), CH1 at x = {cols[0]:g}", above=False)
# labels along the edges
d.text(W / 2, H + 11.5, "XT30 outputs: housings overhang this edge, plugs mate from below (keep ~25 mm free)", size=10, color=NOTE, anchor="middle")
d.text(W + 2.5, 10, "JST GH CAN ports J6..J11", size=10, color=NOTE)
d.text(W + 2.5, 12.5, "mating face at the right edge,", size=10, color=NOTE)
d.text(W + 2.5, 15, "leads exit to the right (keep ~15 mm free)", size=10, color=NOTE)
d.text(W + 2.5, 20, "CAN ports at y = " + ", ".join(f"{PL[r]['y']:g}" for r in ("J6", "J7", "J8", "J9", "J10", "J11")), size=9, color=NOTE)
d.text(-21, 47, "8AWG lug cables", size=10, color=NOTE); d.text(-21, 49.5, "enter from the left", size=10, color=NOTE)

# notes block under the board
ny = H + 14
notes = [
    ("Holes", f"H1..H4: Ø3.2 mm plated, Ø6.4 mm ring pad, no net, M3 standoff Ø ≤ 6 mm. Lugs: Ø5.3 mm plated, Ø10.6 mm pad, M5 × 16 bolt from the top, M5 flange nut under the board."),
    ("Frame", f"KiCad frame: origin at the top-left corner of the board, x to the right, y DOWN, viewed from the component (front) side. CAD bottom-left origin: y' = {H:g} − y."),
    ("Heights", "Front: capacitors C1/C2 Ø16 × 25 mm (tallest), TVS vertical ≈ 12 mm, fuse in clip 10.7 mm, LED 8.7 mm, XT30 housing ≈ 9 mm, GH headers 4.3 mm."),
    ("", "Back: fuses F2/F4 in clips 10.7 mm, XT30 J2/J4 ≈ 9 mm, TVS D1/D3/D5 ≈ 12 mm, lug bolt nut + thread 8.7 mm → standoffs ≥ 12 mm, back must stay reachable."),
    ("Mounting", "4 × M3 × 12 mm standoffs (brass or nylon) + 8 × M3 × 6 screws. The hole pattern is not symmetric: H2 is at (92, 6), H4 at (107.5, 63.5)."),
    ("Dashed", "Dashed outlines are parts on the back of the board. Solid outlines are front parts. Fuse columns at 13.6 mm pitch, odd channels front, even channels back."),
]
for i, (k, v) in enumerate(notes):
    d.text(20, d.Y(ny) + 16 + i * 16, f"{k + ': ' if k else ''}{v}", size=10, color=NOTE, px=True)
d.save(os.path.join(here, "mechanical_pdb.svg"), f"PDB rev10 mechanical: {W:g} × {H:g} × 1.6 mm, top view",
       "Red = holes (drill Ø), grey ring = pad; dimensions in mm from the top-left corner; part outlines are courtyards.")

# ---------------------------------------------------------------- panel / wall --------------------------------------
PW, PH = panel["BOARD_W"], panel["BOARD_H"]
GD = panel["GROMMET_D"]
cut = panel["CUTOUTS"]
PP = {p["ref"]: p for p in panel["PLACEMENTS"]}
gro = panel["GROMMETS"]
gx0, gy0 = gro["GROMMET_48V"]
e = Draw(PW + 40, PH, 150 + 40 * S, 135, extra_w=200, extra_h=230)
e.ox = 150 + 40 * S  # x = 0 is the PCB's left edge; the grommet sits at negative x
for gx in range(-40, int(PW) + 1, 10):
    e.line(gx, 0, gx, PH, stroke="#eee")
    e.text(gx, PH + 2.2, str(gx), size=8, color="#999", anchor="middle")
for gy in range(0, int(PH) + 1, 10):
    e.line(-40, gy, PW, gy, stroke="#eee")
    e.text(-41.2, gy + 0.5, str(gy), size=8, color="#999", anchor="end")
e.rect(0, 0, PW, PH, stroke="#555", dash="6,4", sw=1.5)
e.text(PW - 1, PH - 1.5, "PCB outline 94 × 40 (reference, behind the wall)", size=9, color="#555", anchor="end")
for r in ("MH1", "MH2", "MH3", "MH4"):
    x, y = PP[r]["x"], PP[r]["y"]
    e.hole(x, y, 3.2, label=f"{r} ({x:g}, {y:g})", lx=(-21 if x > PW / 2 else 3.5), ly=-3.5, size=9)
for ref, w, h, dy in cut:
    x, y = PP[ref]["x"], PP[ref]["y"] + dy
    e.rect(x - w / 2, y - h / 2, w, h, stroke=HOLE_C, sw=1.5)
    e.text(x, y - 1.2, ref, size=9, color=HOLE_C, anchor="middle", bold=True)
    e.text(x, y + 1.6, f"{w:g} × {h:g} slot", size=8, color=HOLE_C, anchor="middle")
    e.text(x, y + h / 2 + 2.2, f"centre ({x:g}, {y:.1f})", size=8, color=HOLE_C, anchor="middle")
e.hole(gx0, gy0, 15.9, label=f"GROMMET_48V Ø15.9 ({gx0:g}, {gy0:g})", lx=-11, ly=-10.5, size=9)
# dimensions
e.dim_h(0, PW, -9, f"{PW:g}"); e.dim_v(0, PH, -46, f"{PH:g}")
e.dim_h(0, 5, -4, "5", above=False); e.dim_h(0, 89, -4, "89")
e.dim_v(0, 5, PW + 4, "5", left=False); e.dim_v(0, 35, PW + 9, "35", left=False)
e.dim_h(gx0, 0, PH + 6, f"{-gx0:g}", above=False); e.dim_v(0, gy0, gx0 - 12, f"{gy0:g}")
e.ext(PW, 5, PW + 10, 5); e.ext(PW, 35, PW + 10, 35); e.ext(89, 5, 89, -5); e.ext(gx0, gy0, gx0, PH + 7); e.ext(gx0, gy0, gx0 - 13, gy0)
xs = [PP[c[0]]["x"] for c in cut]
e.dim_h(xs[0], xs[1], 22, f"{xs[1]-xs[0]:g} pitch"); e.dim_h(xs[1], xs[2], 22, f"{xs[2]-xs[1]:g}"); e.dim_h(xs[2], xs[3], 22, f"{xs[3]-xs[2]:g}")
e.dim_v(0, 12.4, PW + 4, "12.4 (slot centres)", left=False)
e.ext(PW, 12.4, PW + 10, 12.4)
ny = PH + 12
notes = [
    ("View", "Seen from OUTSIDE the chassis: the PCB's component (top) side faces the wall, so this is the KiCad top view. Marking the INNER face: mirror left-right (x → −x)."),
    ("Frame", f"x = 0 at the PCB's left edge, y down from the PCB's top edge. CAD bottom-left origin: y' = {PH:g} − y. Add 0.5 to 1.0 mm to every cutout; wall is 3 mm thick."),
    ("M3", "Ø3.2 mm through holes with M3 nylon nut outside, or blind M3 bosses ≥ 6 mm deep. Standoff HIWA TP-5 (M3 × 5 + 6): 5 mm PCB gap, 6 mm stud through the wall."),
    ("Slots", "Kangnex WJ2EDGV-5.08 header bodies (10.16 × 12.2 for 2P, 15.24 × 12.2 for 3P) + 1 mm; 7.8 to 8.3 mm tall, flush with the outer face. Slot centre is 2.4 mm below the pin row."),
    ("Grommet", f"Ø15.9 mm (5/8 in, a 16 mm drill is fine) for the KSS SB16 snap bushing, two Ø6 mm 8AWG cables. Any spot with ≥ 10 mm of wall to the PCB edge works."),
    ("Depth", "Inside: 5 standoff + 1.6 PCB + 9.8 XH header = 16.4 mm below the inner face (limit 20). Outside: header tops flush, plugs WJ2EDGK add ≈ 15 mm plus cable."),
]
for i, (k, v) in enumerate(notes):
    e.text(20, e.Y(ny) + 16 + i * 16, f"{k}: {v}", size=10, color=NOTE, px=True)
e.save(os.path.join(here, "mechanical_panel.svg"), "Bulkhead panel rev7: chassis wall machining (view from outside)",
       "Red = cut in the 3 mm wall; dashed = PCB outline behind it; dimensions in mm in the PCB frame.")
