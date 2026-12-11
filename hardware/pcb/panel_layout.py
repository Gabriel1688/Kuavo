"""
Bulkhead pass-through panel PCB, revision 7 (terminal-block footprints and wall cutouts follow the Kangnex WJ2EDGV-5.08 drawing: 1.6 mm holes, 12.2 mm deep body offset from the pin row; CAN headers are the 3-pin JST GH SM03B-GHS-TB side-entry SMT part, pin 1 CAN_H, 2 CAN_L, 3 GND, the same order on the terminal blocks; 48V bypasses the panel entirely; KiCad project in kicad/panel).

Changes versus revision 1:
  - 48V does not touch the PCB and (since revision 4) uses no studs either: the 48V junction is the
    capacitor bank's screw terminals outside the wall, and one 8AWG pair passes the wall through a
    rubber grommet beside the PCB, then daisy-chains PDB1 -> PDB2.
    The PCB carries only the 24V IMU feed and the three CAN channels.
  - CAN terminal blocks moved from 14 mm to 20 mm pitch (a 3-pin 5.08 mm header body is ~17.5 mm wide).

PCB: 94 x 40 mm, 2-layer, 1.6 mm, THT both sides. Ordered on its own, 1 oz copper, inside
     JLCPCB's 102 x 102 mm special-price bracket. (panelization.py can widen it to 104 mm for a
     V-scored panel with the PDBs; that option is documented but not used.)
  TOP    (faces the chassis wall, 5 mm standoff gap): vertical 5.08 mm pluggable terminal blocks,
         protruding through wall cutouts: J_24V_EXT (2P), J_CAN1_EXT..J_CAN3_EXT (3P).
  BOTTOM (faces the chassis interior): right-angle headers with wire exit toward the lower edge:
         J_24V_INT (XH2.54 2P), J_CAN1_INT..J_CAN3_INT (JST GH SM03B-GHS-TB 3P side-entry SMT, same part as the PDB gateway port).
         CAN pin order 1 CAN_H, 2 CAN_L, 3 GND on headers and terminal blocks alike. CAN1 -> PDB1, CAN2 -> PDB2, CAN3 -> IMU.
         R_GND3: 0R horizontal axial on the bottom, the single bond between CAN3 GND and the 24V return.
  Holes  : 4 x M3 at the corners, 5 mm standoffs.

Wall features outside the PCB (same coordinate frame, x negative = left of the PCB):
  GROMMET_48V : one Ø16 mm hole with a rubber grommet for the two 8AWG 48V cables, >= 10 mm left of the PCB.

Coordinate frame: KiCad's, origin at the PCB top-left corner, y downward. Use these numbers
directly for the script; for a CAD model with a bottom-left origin use y' = 40 - y.

Usage: KiCad PCB editor -> Tools -> Scripting Console -> exec(open(r"<path>/panel_layout.py").read())
Run with plain python3 (no pcbnew) to execute only the geometry collision check.
"""
import os

GROUP_NAME = "panel_autogen"
BOARD_W, BOARD_H = 94.0, 40.0

EXT_Y = 10.0          # pin row of the vertical terminal blocks
INT_Y = 26.0          # pin row of the right-angle headers, wire exit toward y = 40
X_24V = 16.0
CAN_X = [36.0, 56.0, 76.0]     # 20 mm pitch
INT_ROT = 180         # right-angle headers: wire exit toward the bottom edge (y = 40); corrected from the courtyard in build()

# wall grommet for the 48V cable pair, not a footprint; listed for the cutout table and the diagram
GROMMETS = {"GROMMET_48V": (-22.0, 20.0)}
GROMMET_D = 16.0      # panel hole; grommet bore >= 12 mm for two Ø6 mm 8AWG silicone cables


def P(ref, x, y, rot=0, side="top", body=(0, 0, 0, 0), pads=(), pad_under_ok=False):
    return dict(ref=ref, x=x, y=y, rot=rot, side=side, body=body, pads=list(pads), pad_under_ok=pad_under_ok)

PH2 = dict(body=(10.7, 12.7, 0, 2.39), pads=[(2.8, 2.8, -2.54, 0), (2.8, 2.8, 2.54, 0)])              # panel:TerminalBlock_5.08mm_1x02_Vertical_Pluggable (Kangnex: 10.16 x 12.2 body, pins 3.71 from the -y face, 1.6 mm holes)
PH3 = dict(body=(15.8, 12.7, 0, 2.39), pads=[(2.8, 2.8, -5.08, 0), (2.8, 2.8, 0, 0), (2.8, 2.8, 5.08, 0)])  # panel:TerminalBlock_5.08mm_1x03_Vertical_Pluggable (Kangnex: 15.24 x 12.2 body)
XH2 = dict(body=(8.5, 12.6, 0, 3.45), pads=[(1.7, 2, -1.25, 0), (1.7, 2, 1.25, 0)])                     # JST S2B-XH-A, pins centred, wire exit +y
GH3 = dict(body=(8.2, 6.4, 0, 0),                                                      # Connector_JST:JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal, wire exit +y
           pads=[(0.6, 1.7, dx, -1.85) for dx in (-1.25, 0, 1.25)] + [(1.0, 2.7, -3.1, 1.35), (1.0, 2.7, 3.1, 1.35)])  # 3 pins + 2 MP, B.Cu only
RES_H = dict(body=(9.8, 3.1, 0, 0), pads=[(1.6, 1.6, -3.81, 0), (1.6, 1.6, 3.81, 0)])   # R_Axial P7.62 horizontal, re-centred on its pads
HOLE = dict(body=(7, 7, 0, 0), pads=[(6.4, 6.4, 0, 0)])                                 # MountingHole_3.2mm_M3_Pad, no net

PLACEMENTS = [
    P("MH1", 5, 5, **HOLE),
    P("MH2", BOARD_W - 5, 5, **HOLE),
    P("MH3", 5, BOARD_H - 5, **HOLE),
    P("MH4", BOARD_W - 5, BOARD_H - 5, **HOLE),
    P("J_24V_EXT", X_24V, EXT_Y, 0, "top", **PH2),
    P("J_24V_INT", X_24V, INT_Y, INT_ROT, "bottom", **XH2),
    P("R_GND3", 26, 36, 0, "bottom", **RES_H),     # CAN3 GND <-> 24V GND single-point bond
]
for i, x in enumerate(CAN_X):
    PLACEMENTS += [
        P(f"J_CAN{i + 1}_EXT", x, EXT_Y, 0, "top", **PH3),
        P(f"J_CAN{i + 1}_INT", x, INT_Y, INT_ROT, "bottom", **GH3),
    ]

# wall cutouts implied by the top-side parts: (ref, w, h, dy) rectangular, Kangnex body (N x 5.08 by 12.2) + 1 mm tolerance;
# the body is not centred on the pin row: it spans y -3.71 .. +8.49 from the pins, so the slot centre sits dy = +2.39 from the pin row
CUTOUTS = [("J_24V_EXT", 11.2, 13.2, 2.39)] + [(f"J_CAN{i + 1}_EXT", 16.2, 13.2, 2.39) for i in range(3)]


# --------------------------------------------------------------------------- geometry check
def _box(p, b):
    w, h, dx, dy = b
    return (p["x"] + dx - w / 2, p["y"] + dy - h / 2, p["x"] + dx + w / 2, p["y"] + dy + h / 2)


def _hit(a, b, gap=0.0):
    return a[0] < b[2] + gap and b[0] < a[2] + gap and a[1] < b[3] + gap and b[1] < a[3] + gap


def check_geometry():
    problems = []
    parts = [(p, _box(p, p["body"]), [_box(p, b) for b in p["pads"]]) for p in PLACEMENTS]
    for i, (pa, ba, pads_a) in enumerate(parts):
        if ba[0] < 0 or ba[1] < 0 or ba[2] > BOARD_W or ba[3] > BOARD_H:
            problems.append(f"{pa['ref']} leaves the board outline")
        for pb, bb, pads_b in parts[i + 1:]:
            same = pa["side"] == pb["side"]
            if same and _hit(ba, bb):
                problems.append(f"{pa['ref']} body overlaps {pb['ref']} body ({pa['side']})")
            for x in pads_a:
                for y in pads_b:
                    if _hit(x, y, 0.5):
                        problems.append(f"{pa['ref']} pads overlap {pb['ref']} pads")
            if not same:
                if not pa["pad_under_ok"] and any(_hit(ba, y) for y in pads_b):
                    problems.append(f"{pb['ref']} pads sit under {pa['ref']} body ({pa['side']})")
                if not pb["pad_under_ok"] and any(_hit(bb, x) for x in pads_a):
                    problems.append(f"{pa['ref']} pads sit under {pb['ref']} body ({pb['side']})")
    # the grommet hole must leave >= 10 mm of wall to the PCB outline (cable bend + grommet lip)
    for ref, (gx, gy) in GROMMETS.items():
        if gx + GROMMET_D / 2 + 10 > 0:
            problems.append(f"{ref} hole is closer than 10 mm to the PCB outline")
    if problems:
        print("GEOMETRY CHECK FAILED:")
        for q in sorted(set(problems)):
            print("  -", q)
    else:
        top = sum(1 for p in PLACEMENTS if p["side"] == "top")
        print(f"Geometry check passed: {len(PLACEMENTS)} parts ({top} top, {len(PLACEMENTS) - top} bottom), "
              f"{len(GROMMETS)} wall grommet, no overlaps.")
    return not problems


def cutout_table():
    rows = [("M3 mounting holes", "(5,5) (89,5) (5,35) (89,35)", "Ø3.2 or blind M3 boss")]
    for ref, w, h, dy in CUTOUTS:
        p = next(q for q in PLACEMENTS if q["ref"] == ref)
        rows.append((ref, f"({p['x']:.0f},{p['y'] + dy:.1f})", f"{w:.1f} x {h:.1f} mm slot"))
    for ref, (gx, gy) in GROMMETS.items():
        rows.append((ref, f"({gx:.0f},{gy:.0f})", f"Ø{GROMMET_D:.0f} mm hole, rubber grommet"))
    return rows


# --------------------------------------------------------------------------- KiCad part
def build(board, pcbnew):
    mm = pcbnew.FromMM
    created = []
    try:
        for g in list(board.Groups()):
            if g.GetName() == GROUP_NAME:
                for it in list(g.GetItems()):
                    board.Remove(it)
                board.Remove(g)
                print("Removed items from the previous run.")
    except Exception as e:
        print("Warning: could not clean the previous run:", e)
    group = pcbnew.PCB_GROUP(board)
    group.SetName(GROUP_NAME)
    board.Add(group)

    def keep(item):
        board.Add(item)
        group.AddItem(item)
        created.append(item)

    pts = [(0, 0), (BOARD_W, 0), (BOARD_W, BOARD_H), (0, BOARD_H)]
    for i in range(4):
        seg = pcbnew.PCB_SHAPE(board)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetLayer(board.GetLayerID("Edge.Cuts"))
        seg.SetWidth(mm(0.15))
        seg.SetStart(pcbnew.VECTOR2I_MM(*pts[i]))
        seg.SetEnd(pcbnew.VECTOR2I_MM(*pts[(i + 1) % 4]))
        keep(seg)

    def load_hole(ref):
        for var in ("KICAD10_FOOTPRINT_DIR", "KICAD9_FOOTPRINT_DIR", "KICAD8_FOOTPRINT_DIR", "KICAD7_FOOTPRINT_DIR"):
            lib = os.path.join(os.environ.get(var, ""), "MountingHole.pretty")
            if os.path.isdir(lib):
                fp = pcbnew.FootprintLoad(lib, "MountingHole_3.2mm_M3_Pad")
                if fp:
                    fp.SetReference(ref)
                    keep(fp)
                    return fp
        return None

    def set_side(fp, side, pos):
        want_bottom = side == "bottom"
        if fp.IsFlipped() == want_bottom:
            return
        try:                                   # KiCad 9
            fp.Flip(pos, pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        except (AttributeError, TypeError):
            try:                               # KiCad 7 / 8: aFlipLeftRight=True keeps the y exit direction
                fp.Flip(pos, True)
            except TypeError:
                fp.SetLayerAndFlip(pcbnew.B_Cu if want_bottom else pcbnew.F_Cu)

    missing = []
    for p in PLACEMENTS:
        fp = board.FindFootprintByReference(p["ref"])
        if fp is None and p["ref"].startswith("MH"):
            fp = load_hole(p["ref"])
        if fp is None:
            missing.append(p["ref"])
            continue
        pos = pcbnew.VECTOR2I_MM(p["x"], p["y"])
        set_side(fp, p["side"], pos)
        fp.SetPosition(pos)
        fp.SetOrientationDegrees(p["rot"])

    def pin_centroid(fp):
        pins = [p for p in fp.Pads() if p.GetNumber()]
        return (sum(p.GetPosition().x for p in pins) / len(pins), sum(p.GetPosition().y for p in pins) / len(pins))

    # right-angle headers on the bottom: a flipped footprint rotates the other way, and the XH footprint is
    # anchored on pin 1, so set each one from its pads and courtyard: wire exit toward +y, pins centred on (x, y).
    for p in PLACEMENTS:
        fp = board.FindFootprintByReference(p["ref"])
        if not fp or not (p["ref"].endswith("_INT") or p["ref"] == "R_GND3"):
            continue
        if p["ref"].endswith("_INT"):
            crt = fp.GetCourtyard(pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd).BBox()
            if crt.GetCenter().y < pin_centroid(fp)[1]:
                fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
        cx, cy = pin_centroid(fp)
        fp.Move(pcbnew.VECTOR2I(int(mm(p["x"]) - cx), int(mm(p["y"]) - cy)))

    if missing:
        print("Footprints NOT found on the board (check reference names):", ", ".join(missing))
    pcbnew.Refresh()
    print(f"Panel layout rev7 done: {BOARD_W:.0f} x {BOARD_H:.0f} mm, {len(created)} items in group '{GROUP_NAME}'.")
    print("Wall cutouts (KiCad frame, y down):")
    for r in cutout_table():
        print("  %-18s %-28s %s" % r)


if check_geometry():
    try:
        import pcbnew
    except ImportError:
        pcbnew = None
        print("pcbnew not available: dry run only, nothing was placed.")
        for r in cutout_table():
            print("  %-18s %-28s %s" % r)
    if pcbnew:
        build(pcbnew.GetBoard(), pcbnew)
