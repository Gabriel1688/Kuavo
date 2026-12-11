"""
PDB layout generator, revision 10 (test points on the 1.0 mm-hole pad for a 0.64 mm square header pin; motor ports J6..J10 are 2-pin JST GH SM02B-GHS-TB, pin 1 CAN_H, 2 CAN_L; the gateway port J11 is 3-pin SM03B-GHS-TB, pin 1 CAN_H, 2 CAN_L, 3 CAN_GND; all side-entry SMT with the mating face at the right edge); revision 7: two-sided, interleaved 6.35x32 fuses in Littelfuse 122 clips, 5 channels, bus-live bleed LED.
Footprint envelopes are the measured KiCad courtyards and pads (see kicad/pdb/make_board.py).

Board: 112 x 67 mm, 2-layer, 1 oz copper, THT on both sides (branches run on both layers).
  Left   : +48V / GND M5 lugs, C1/C2 bus caps, TP_IN, TP_GND1, LED1 + R1 (bus-live / bleed)
  Middle : 5 channels at 13.6 mm pitch. Odd channels (1,3,5) have fuse + XT30 on TOP,
           even channels (2,4) have fuse + XT30 on BOTTOM. Each TVS sits on the side
           opposite its own fuse, 6 mm left of the column centre, between the inner clip legs.
           Fuse clips: Littelfuse 102/122 series straight leads (datasheet): two O1.98 holes per
           clip 7.62 mm apart IN LINE with the fuse, outer holes 34.21 mm apart ("A" = 1.347 in for
           a 1-1/4 in fuse), clip centres 26.59 mm apart, clip 7.87 mm wide, 10.67 mm tall.
           XT30PW-M outputs face the bottom edge; the 13.6 mm pitch is set by the XT30PW-M
           housing (13.9 mm wide, locating pegs 11 mm apart, 1.45 mm inside the housing edge): the
           pins and pegs of the bottom-side neighbour must clear the top-side housing.
  Right  : R_GND, then 6 x 1.25 mm CAN headers on the right edge (#1..#5 motors, #6 gateway)
  Holes  : 4 x M3 (H1 top-left corner, H3 mid-left edge, H2 above CH5, H4 bottom-right corner)

Mounting: the back carries 2 fuses and 2 XT30s, so use standoffs >= 12 mm and keep the back
reachable for fuse changes. Assemble everything first, insert the fuses last.

Usage: KiCad PCB editor -> Tools -> Scripting Console -> exec(open(r"<path>/pdb_layout.py").read())
Run with plain python3 (no pcbnew) to execute only the geometry collision check.
kicad/pdb/make_board.py builds the board from the netlist and runs this script on it.
"""
import os

PWR_NET = "+48V"
GND_NET = "GND"
GROUP_NAME = "pdb_autogen"

BOARD_W, BOARD_H = 112.0, 67.0

CH_PITCH = 13.6
CH_X = [40.0 + CH_PITCH * i for i in range(5)]    # CH1..CH5: 40, 53.6, 67.2, 80.8, 94.4
FUSE_Y = 29.5        # clip legs at 12.4 / 20.0 (+48V, inside the strip) and 39.0 / 46.6 (output)
TVS_Y = 33.0         # opposite side: pads at 25.38 (GND) and 40.62 (branch)
TVS_DX = -6.0        # TVS column offset: its pads must clear the inner clip legs at x = column centre
XT30_Y = 54.5        # pin row; pegs at 64.5, plug face overhangs the bottom edge (67)
XT30_DX = -2.5       # XT30PW-M anchor is pin 1; the pin pair is centred on the column with this offset
CAN_X = 108.7         # GH header origin: MP pads end at 111.4 (0.6 mm from the edge), mating face at 111.15
CAN_Y = [6.0 + 9.8 * i for i in range(6)]
PWR_STRIP_X, PWR_STRIP_Y = 100.3, 22.0    # +48V strip: x 3..100.3, y 3..22, both layers
PWR_COL_X, PWR_COL_Y = 34.0, 52.0         # +48V left column (top layer only) for the caps

XT30_ROT = 180       # plug faces the bottom board edge
FUSE_ROT = 90        # auto-corrected from the netlist: +48V clip on top
TVS_ROT = 90         # auto-corrected from the netlist: GND lead on top (near the +48V strip side)

# Each placement: dict(ref, x, y, rot, side, body=(w,h,dx,dy), pads=[(w,h,dx,dy), ...], pad_under_ok)
# body = courtyard on its own side (measured in KiCad after rotation); pads = copper on BOTH sides.
# pad_under_ok = another part's pads may sit under this body (fuse: glass sits ~2.5 mm above board).
def P(ref, x, y, rot=0, side="top", body=(0, 0, 0, 0), pads=(), pad_under_ok=False):
    return dict(ref=ref, x=x, y=y, rot=rot, side=side, body=body, pads=list(pads), pad_under_ok=pad_under_ok)

LUG = dict(body=(11.2, 11.2, 0, 0), pads=[(10.6, 10.6, 0, 0)])                       # MountingHole_5.3mm_M5_Pad
CAP = dict(body=(16.6, 16.6, 0, 3.75), pads=[(2.4, 2.4, 0, 0), (2.4, 2.4, 0, 7.5)])   # CP_Radial_D16 P7.5, GND pad below
TP = dict(body=(3.0, 3.0, 0, 0), pads=[(2.0, 2.0, 0, 0)])   # TestPoint_THTPad_D2.0mm_Drill1.0mm
RES = dict(body=(5.2, 3.1, 1.05, 0), pads=[(1.6, 1.6, 0, 0), (1.6, 1.6, 2.54, 0)])    # R_Axial vertical, rot 0
RES_V = dict(body=(3.1, 5.2, 0, 1.05), pads=[(1.6, 1.6, 0, 0), (1.6, 1.6, 0, 2.54)])  # same, rot 90
LED = dict(body=(6.5, 6.5, 0, -1.27), pads=[(1.8, 1.8, 0, 0), (1.8, 1.8, 0, -2.54)])  # LED_D5.0mm, rot 90
HOLE = dict(body=(7, 7, 0, 0), pads=[(6.4, 6.4, 0, 0)])                              # MountingHole_3.2mm_M3_Pad
FUSE = dict(body=(8.4, 37.8, 0, 0), pad_under_ok=True,                                 # pdb:Fuseholder_Clip-6.3x32mm_Littelfuse_102_122_Pair_P26.59mm, rot 90
            pads=[(4, 4, 0, -17.105), (4, 4, 0, -9.485), (4, 4, 0, 9.485), (4, 4, 0, 17.105)])
TVS = dict(body=(5.8, 19.1, 0, 0), pads=[(3.2, 3.2, 0, -7.62), (3.2, 3.2, 0, 7.62)])  # DO-201AD P15.24, re-centred on its pads
XT30 = dict(body=(14.4, 14.8, 2.5, 5.1),                                               # AMASS XT30PW-M, rot 180, anchor = pin 1;
            pads=[(3.5, 3.5, 0, 0), (3.5, 3.5, 5, 0), (1.4, 1.4, -3, 10), (1.4, 1.4, 8, 10)])  # body modelled to the board edge only
GH2 = dict(body=(6.4, 6.96, 0, 0),                                                     # Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal, rot 90, mating face +x
           pads=[(1.7, 0.6, -1.85, dy) for dy in (-0.625, 0.625)] + [(2.7, 1.0, 1.35, -2.475), (2.7, 1.0, 1.35, 2.475)])  # 2 pins + 2 MP, F.Cu only
GH3 = dict(body=(6.4, 8.2, 0, 0),                                                      # Connector_JST:JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal, rot 90, mating face +x
           pads=[(1.7, 0.6, -1.85, dy) for dy in (-1.25, 0, 1.25)] + [(2.7, 1.0, 1.35, -3.1), (2.7, 1.0, 1.35, 3.1)])      # 3 pins + 2 MP, F.Cu only

PLACEMENTS = [
    P("J_IN_POS", 13, 16, **LUG),
    P("J_IN_NEG", 9.5, 57, **LUG),
    P("C1", 24, 31, 90, **CAP),
    P("C2", 24, 49, 90, **CAP),
    P("TP_IN", 22, 8, **TP),
    P("TP_GND1", 20, 64.5, **TP),
    P("LED1", 12, 30, 90, **LED),        # bus-live indicator / capacitor bleed
    P("R1", 11.5, 42, 0, **RES),         # 15k 1/2W, +48V -> LED1 anode
    P("R_GND", 100.6, 33, 90, **RES_V),  # 0R, CAN_GND -> GND star point
    P("H1", 5, 5, **HOLE),
    P("H2", 92, 6, **HOLE),
    P("H3", 5, 38, **HOLE),
    P("H4", 107.5, 63.5, **HOLE),
]
for i, x in enumerate(CH_X):
    n = i + 1
    fuse_side = "top" if n % 2 else "bottom"
    tvs_side = "bottom" if n % 2 else "top"
    PLACEMENTS += [
        P(f"F{n}", x, FUSE_Y, FUSE_ROT, fuse_side, **FUSE),
        P(f"D{n}", x + TVS_DX, TVS_Y, TVS_ROT, tvs_side, **TVS),
        P(f"J{n}", x + XT30_DX, XT30_Y, XT30_ROT, fuse_side, **XT30),
    ]
for i, y in enumerate(CAN_Y):
    PLACEMENTS.append(P(f"J{i + 6}", CAN_X, y, 90, "top", **(GH3 if i == 5 else GH2)))   # auto-corrected in build(): mating face toward +x

# via bands chosen to be pad-free; every spot is still checked against real pads in KiCad
PWR_VIAS = [(x, y) for x in range(34, 100, 4) for y in (5.0, 8.5) if not (88 <= x <= 96 and y < 10)]
GND_VIAS = [(x + 5, y) for x in CH_X for y in (26, 31, 38, 44)]   # right of each column (TVS is on the left)
GND_VIAS += [(28, 62), (32, 62)]
GND_VIAS += [(100.9, y) for y in (14, 20, 44, 50)]

ZONES = [
    (PWR_NET, "F.Cu", 1, [(3, 3), (PWR_STRIP_X, 3), (PWR_STRIP_X, PWR_STRIP_Y), (PWR_COL_X, PWR_STRIP_Y),
                          (PWR_COL_X, PWR_COL_Y), (3, PWR_COL_Y)]),
    (PWR_NET, "B.Cu", 1, [(3, 3), (PWR_STRIP_X, 3), (PWR_STRIP_X, PWR_STRIP_Y), (3, PWR_STRIP_Y)]),
    (GND_NET, "F.Cu", 0, [(3, 3), (BOARD_W - 3, 3), (BOARD_W - 3, BOARD_H - 3), (3, BOARD_H - 3)]),
    (GND_NET, "B.Cu", 0, [(3, 3), (BOARD_W - 3, 3), (BOARD_W - 3, BOARD_H - 3), (3, BOARD_H - 3)]),
]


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
    for (vx, vy), net in [(v, PWR_NET) for v in PWR_VIAS] + [(v, GND_NET) for v in GND_VIAS]:
        for p, _, pads in parts:
            if any(_hit((vx - 0.45, vy - 0.45, vx + 0.45, vy + 0.45), b, 0.4) for b in pads):
                problems.append(f"{net} via at ({vx},{vy}) too close to pads of {p['ref']}")
    if problems:
        print("GEOMETRY CHECK FAILED:")
        for q in sorted(set(problems)):
            print("  -", q)
    else:
        top = sum(1 for p in PLACEMENTS if p["side"] == "top")
        print(f"Geometry check passed: {len(PLACEMENTS)} parts ({top} top, {len(PLACEMENTS) - top} bottom), "
              f"{len(PWR_VIAS)} {PWR_NET} vias, {len(GND_VIAS)} {GND_NET} vias, no overlaps.")
    return not problems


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
                fp = pcbnew.FootprintLoad(lib, "MountingHole_3.2mm_M3")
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
            try:                               # KiCad 7 / 8: aFlipLeftRight=True
                fp.Flip(pos, True)
            except TypeError:
                fp.SetLayerAndFlip(pcbnew.B_Cu if want_bottom else pcbnew.F_Cu)

    missing = []
    for p in PLACEMENTS:
        fp = board.FindFootprintByReference(p["ref"])
        if fp is None and p["ref"].startswith("H"):
            fp = load_hole(p["ref"])
        if fp is None:
            missing.append(p["ref"])
            continue
        pos = pcbnew.VECTOR2I_MM(p["x"], p["y"])
        set_side(fp, p["side"], pos)
        fp.SetPosition(pos)
        fp.SetOrientationDegrees(p["rot"])

    def pad_centroid(fp):
        pads = list(fp.Pads())
        return (sum(p.GetPosition().x for p in pads) / len(pads), sum(p.GetPosition().y for p in pads) / len(pads))

    def put_net_below(ref, net, below):
        fp = board.FindFootprintByReference(ref)
        if not fp:
            return
        cy = pad_centroid(fp)[1]
        for pad in fp.Pads():
            if pad.GetNetname() == net:
                is_below = pad.GetPosition().y > cy
                if is_below != below:
                    fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
                return

    def centre_on_pads(ref, x, y):
        # for footprints anchored on pad 1 (D_DO-201AD): put the pad centroid at (x, y)
        fp = board.FindFootprintByReference(ref)
        if fp:
            cx, cy = pad_centroid(fp)
            fp.Move(pcbnew.VECTOR2I(int(mm(x) - cx), int(mm(y) - cy)))

    def fix_xt30(ref, col):
        # XT30PW-M: anchor is pin 1 and a flipped footprint rotates the other way, so set the part
        # from its pads: pegs toward the board edge (+y), pin pair centred on the column at XT30_Y.
        fp = board.FindFootprintByReference(ref)
        if not fp:
            return
        pins = [p for p in fp.Pads() if p.GetNumber() in ("1", "2")]
        pegs = [p for p in fp.Pads() if p.GetNumber() not in ("1", "2")]
        if pegs and sum(p.GetPosition().y for p in pegs) / len(pegs) < sum(p.GetPosition().y for p in pins) / len(pins):
            fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
        cx = sum(p.GetPosition().x for p in pins) / len(pins)
        cy = sum(p.GetPosition().y for p in pins) / len(pins)
        fp.Move(pcbnew.VECTOR2I(int(mm(col) - cx), int(mm(XT30_Y) - cy)))

    for n in range(1, 6):
        fix_xt30(f"J{n}", CH_X[n - 1])
        put_net_below(f"F{n}", PWR_NET, False)   # +48V clip up, inside the strip
        put_net_below(f"D{n}", GND_NET, False)   # GND lead up, branch lead toward the output clip
        centre_on_pads(f"D{n}", CH_X[n - 1] + TVS_DX, TVS_Y)
    for n in range(6, 12):
        # GH side-entry header: the courtyard centre lies on the mating-face side of the pin row; wires exit toward +x
        fp = board.FindFootprintByReference(f"J{n}")
        if fp:
            pins = [p for p in fp.Pads() if p.GetNumber() in ("1", "2", "3")]
            crt = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
            if crt.GetCenter().x < sum(p.GetPosition().x for p in pins) / len(pins):
                fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
                fp.SetPosition(pcbnew.VECTOR2I_MM(CAN_X, CAN_Y[n - 6]))
    put_net_below("C1", GND_NET, True)
    put_net_below("C2", GND_NET, True)

    layer_id = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu}
    for net_name, layer, prio, poly in ZONES:
        net = board.FindNet(net_name)
        if not net:
            print(f"Warning: net {net_name} not found, zone skipped")
            continue
        z = pcbnew.ZONE(board)
        z.SetLayer(layer_id[layer])
        z.SetNet(net)
        (getattr(z, "SetAssignedPriority", None) or z.SetPriority)(prio)
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetMinThickness(mm(0.5))
        # 1 mm copper gap from every other net (KiCad default is 0.5 mm): above the IPC-2221 bare-copper
        # 0.6 mm for <= 100 V, so the 48 V / GND spacing does not depend on the solder mask.
        z.SetLocalClearance(mm(1.0))
        ol = z.Outline()
        ol.NewOutline()
        for x, y in poly:
            ol.Append(pcbnew.VECTOR2I_MM(x, y))
        keep(z)

    def pad_conflict(pos, net_name):
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                if pad.GetNetname() == net_name:
                    continue
                bb = pad.GetBoundingBox()
                bb.Inflate(mm(0.4) + mm(0.45))
                if bb.Contains(pos):
                    return f"{fp.GetReference()}.{pad.GetNumber()}"
        return None

    for spots, net_name in ((PWR_VIAS, PWR_NET), (GND_VIAS, GND_NET)):
        net = board.FindNet(net_name)
        if not net:
            print(f"Warning: net {net_name} not found, vias skipped")
            continue
        skipped = 0
        for x, y in spots:
            pos = pcbnew.VECTOR2I_MM(x, y)
            hit = pad_conflict(pos, net_name)
            if hit:
                skipped += 1
                print(f"  via {net_name} at ({x},{y}) skipped: too close to {hit}")
                continue
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pos)
            via.SetDrill(mm(0.5))
            via.SetWidth(mm(0.9))
            via.SetNet(net)
            keep(via)
        print(f"{net_name}: {len(spots) - skipped} vias placed, {skipped} skipped")

    try:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    except Exception as e:
        print("Zone fill failed, fill manually (B):", e)

    if missing:
        print("Footprints NOT found on the board (check reference names):", ", ".join(missing))
    pcbnew.Refresh()
    print(f"PDB layout rev10 done: {BOARD_W:.0f} x {BOARD_H:.0f} mm, {len(created)} items in group '{GROUP_NAME}'.")


if check_geometry():
    try:
        import pcbnew
    except ImportError:
        pcbnew = None
        print("pcbnew not available: dry run only, nothing was placed.")
    if pcbnew:
        build(pcbnew.GetBoard(), pcbnew)
