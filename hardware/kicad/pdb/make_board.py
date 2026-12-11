"""
Build pdb.kicad_pcb from a netlist table, then run ../../pcb/pdb_layout.py on it and add the
branch, CAN and LED tracks. Run with the Flatpak KiCad's Python:

    kicad-python make_board.py          (wrapper in ~/.local/bin)

Overwrites pdb.kicad_pcb in this folder. The schematic is not generated here.
"""
import os, sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.abspath(os.path.join(HERE, "..", ".."))           # hardware
LAYOUT = os.path.join(HW, "pcb", "pdb_layout.py")
OUT = os.path.join(HERE, "pdb.kicad_pcb")
PROJ_LIB = os.path.join(HERE, "pdb.pretty")
SYS_LIB = next(d for d in ("/app/extensions/Library/footprints",
                           os.path.expanduser("~/.local/share/kicad/footprints"),
                           "/usr/share/kicad/footprints") if os.path.isdir(d))
mm = pcbnew.FromMM

NETS = ["+48V", "GND", "LED_A", "CAN_L", "CAN_H", "CAN_GND"] + [f"CH{n}" for n in range(1, 6)]

# ref: (library, footprint, value, {pad: net})
PARTS = {
    "J_IN_POS": ("MountingHole", "MountingHole_5.3mm_M5_Pad", "+48V IN", {"1": "+48V"}),
    "J_IN_NEG": ("MountingHole", "MountingHole_5.3mm_M5_Pad", "GND IN", {"1": "GND"}),
    "C1": ("Capacitor_THT", "CP_Radial_D16.0mm_P7.50mm", "1000uF 63V", {"1": "+48V", "2": "GND"}),
    "C2": ("Capacitor_THT", "CP_Radial_D16.0mm_P7.50mm", "1000uF 63V", {"1": "+48V", "2": "GND"}),
    "TP_IN": ("TestPoint", "TestPoint_THTPad_D2.0mm_Drill1.0mm", "+48V", {"1": "+48V"}),   # 1.0 mm hole takes a 0.64 mm square header pin
    "TP_GND1": ("TestPoint", "TestPoint_THTPad_D2.0mm_Drill1.0mm", "GND", {"1": "GND"}),
    "LED1": ("LED_THT", "LED_D5.0mm", "LED 5mm", {"1": "GND", "2": "LED_A"}),          # 1 = K, 2 = A
    "R1": ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical", "15k 0.5W", {"1": "+48V", "2": "LED_A"}),
    "R_GND": ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical", "0R", {"1": "GND", "2": "CAN_GND"}),
}
for n in range(1, 5):
    PARTS[f"H{n}"] = ("MountingHole", "MountingHole_3.2mm_M3_Pad", "M3", {})   # ring pad keeps the pours 0.2 mm off the hole
for n in range(1, 6):
    PARTS[f"F{n}"] = ("pdb", "Fuseholder_Clip-6.3x32mm_Littelfuse_102_122_Pair_P26.59mm", "15A MDA 6.3x32", {"1": "+48V", "2": f"CH{n}"})
    PARTS[f"D{n}"] = ("Diode_THT", "D_DO-201AD_P15.24mm_Horizontal", "1.5KE56CA", {"1": "GND", "2": f"CH{n}"})
    PARTS[f"J{n}"] = ("Connector_AMASS", "AMASS_XT30PW-M_1x02_P2.50mm_Horizontal", f"XT30 CH{n}", {"1": f"CH{n}", "2": "GND"})
for n in range(6, 12):
    if n == 11:   # gateway port: 3-pin, carries CAN_GND to the panel
        PARTS[f"J{n}"] = ("Connector_JST", "JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal", "CAN 6 GW", {"1": "CAN_H", "2": "CAN_L", "3": "CAN_GND"})
    else:         # motor ports: 2-pin, H and L only (the DM motor socket is H, L)
        PARTS[f"J{n}"] = ("Connector_JST", "JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal", f"CAN {n - 5}", {"1": "CAN_H", "2": "CAN_L"})


def load_fp(lib, name):
    path = PROJ_LIB if lib == "pdb" else os.path.join(SYS_LIB, lib + ".pretty")
    fp = pcbnew.FootprintLoad(path, name)
    if fp is None:
        sys.exit(f"footprint {lib}:{name} not found in {path}")
    try:
        fp.SetFPIDAsString(f"{lib}:{name}")
    except AttributeError:
        pass
    return fp


def pad_pos(board, ref, net):
    fp = board.FindFootprintByReference(ref)
    for pad in fp.Pads():
        if pad.GetNetname() == net:
            return pad.GetPosition()
    raise SystemExit(f"{ref} has no pad on {net}")


def track(board, a, b, width, layer, net):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(a)
    t.SetEnd(b)
    t.SetWidth(mm(width))
    t.SetLayer(layer)
    t.SetNet(board.FindNet(net))
    board.Add(t)
    return t


def via(board, pos, net):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pos)
    v.SetDrill(mm(0.4))
    v.SetWidth(mm(0.8))
    v.SetNet(board.FindNet(net))
    board.Add(v)


def main():
    if os.path.exists(OUT):
        os.remove(OUT)
    board = pcbnew.NewBoard(OUT)
    ds = board.GetDesignSettings()
    ds.m_MinClearance = mm(0.2)
    ds.m_TrackMinWidth = mm(0.2)
    ds.m_CopperEdgeClearance = mm(0.3)

    for name in NETS:
        board.Add(pcbnew.NETINFO_ITEM(board, name))

    for ref, (lib, name, value, pins) in PARTS.items():
        fp = load_fp(lib, name)
        fp.SetReference(ref)
        fp.SetValue(value)
        for pad in fp.Pads():
            net = pins.get(pad.GetNumber())
            if net:
                pad.SetNet(board.FindNet(net))
        board.Add(fp)
    print(f"{len(PARTS)} footprints placed on the board from the netlist table")

    # placement, zones, vias: the design's own layout script
    src = open(LAYOUT).read().split("\nif check_geometry():")[0]
    ns = {"__name__": "pdb_layout", "__file__": LAYOUT}
    exec(src, ns)
    if not ns["check_geometry"]():
        sys.exit("layout geometry check failed")
    ns["build"](board, pcbnew)

    # branch tracks, on BOTH copper layers (1 oz board): 6 mm wide between the two output-clip legs (both on the
    # column centre, 7.62 mm apart), then 4 mm from the outer leg to XT30 pin 1; the TVS branch pad (6 mm left of
    # the column) joins the inner leg with a 2 mm stub, it carries only transients. All ends are through-hole pads,
    # so the two layers are joined at both ends. 1 oz, both layers, IPC-2221 external, 20 °C rise: ~24 A on the
    # 6 mm run, ~18 A on the 4 mm run, against a 15 A fuse.
    for n in range(1, 6):
        col = mm(ns["CH_X"][n - 1])
        tvs = pad_pos(board, f"D{n}", f"CH{n}")
        legs = sorted(p.GetPosition().y for p in board.FindFootprintByReference(f"F{n}").Pads() if p.GetNetname() == f"CH{n}")
        inner, outer = pcbnew.VECTOR2I(col, legs[0]), pcbnew.VECTOR2I(col, legs[-1])
        pin = pad_pos(board, f"J{n}", f"CH{n}")
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            track(board, tvs, inner, 2.0, layer, f"CH{n}")
            track(board, inner, outer, 6.0, layer, f"CH{n}")
            track(board, outer, pin, 4.0, layer, f"CH{n}")

    # CAN bus: J6..J10 (2-pin, H and L) and J11 (3-pin, H, L, GND), GH SMT pads on F.Cu only, pin row inboard of the housing, chained on three
    # vertical buses inboard of the pin row: CAN_L on F.Cu at -2.2, CAN_H on B.Cu at -4.0, CAN_GND on F.Cu at
    # -5.0 (R_GND sits further inboard and reaches it without crossing anything). Each stub leaves its pad on
    # F.Cu; the H stub drops to B.Cu through a via at -1.3; the GND stub drops at -1.3 to pass under the L bus,
    # comes back up at -3.1 and crosses the H bus (B.Cu) on F.Cu.
    heads = [board.FindFootprintByReference(f"J{n}") for n in range(6, 12)]
    pin_x = min(p.GetPosition().x for fp in heads for p in fp.Pads() if p.GetNumber() in ("1", "2", "3"))
    F, B = pcbnew.F_Cu, pcbnew.B_Cu
    X = lambda dx: pin_x + mm(dx)
    BUS = {"CAN_L": (-2.2, F), "CAN_H": (-4.0, B), "CAN_GND": (-5.0, F)}
    ys = {net: [] for net in BUS}
    for fp in heads:
        for p in fp.Pads():
            net = p.GetNetname()
            if net not in BUS:
                continue
            y = p.GetPosition().y
            pad = pcbnew.VECTOR2I(pin_x, y)
            bx, layer = BUS[net]
            if net == "CAN_L":
                track(board, pad, pcbnew.VECTOR2I(X(bx), y), 0.3, F, net)
            elif net == "CAN_H":
                track(board, pad, pcbnew.VECTOR2I(X(-1.3), y), 0.3, F, net)
                via(board, pcbnew.VECTOR2I(X(-1.3), y), net)
                track(board, pcbnew.VECTOR2I(X(-1.3), y), pcbnew.VECTOR2I(X(bx), y), 0.3, B, net)
            else:
                track(board, pad, pcbnew.VECTOR2I(X(-1.3), y), 0.3, F, net)
                via(board, pcbnew.VECTOR2I(X(-1.3), y), net)
                track(board, pcbnew.VECTOR2I(X(-1.3), y), pcbnew.VECTOR2I(X(-3.1), y), 0.3, B, net)
                via(board, pcbnew.VECTOR2I(X(-3.1), y), net)
                track(board, pcbnew.VECTOR2I(X(-3.1), y), pcbnew.VECTOR2I(X(bx), y), 0.3, F, net)
            ys[net].append(y)
    r = pad_pos(board, "R_GND", "CAN_GND")
    track(board, r, pcbnew.VECTOR2I(X(BUS["CAN_GND"][0]), r.y), 0.3, F, "CAN_GND")
    ys["CAN_GND"].append(r.y)
    for net, (bx, layer) in BUS.items():
        track(board, pcbnew.VECTOR2I(X(bx), min(ys[net])), pcbnew.VECTOR2I(X(bx), max(ys[net])), 0.3, layer, net)

    # LED: R1 pad 2 -> LED1 anode
    a = pad_pos(board, "R1", "LED_A")
    b = pad_pos(board, "LED1", "LED_A")
    mid = pcbnew.VECTOR2I(a.x, b.y)
    track(board, a, mid, 0.4, pcbnew.F_Cu, "LED_A")
    track(board, mid, b, 0.4, pcbnew.F_Cu, "LED_A")

    # silkscreen tidy-up: mounting holes need no label, fuse labels go beside the glass, R_GND label inboard
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref.startswith("H"):
            fp.Reference().SetVisible(False)
        elif ref.startswith("F"):
            fp.Reference().SetPosition(fp.GetPosition() + pcbnew.VECTOR2I(mm(-6.2), mm(-8)))
            fp.Reference().SetTextAngleDegrees(90)
        elif ref == "R_GND":
            fp.Reference().SetPosition(fp.GetPosition() + pcbnew.VECTOR2I(0, mm(6.5)))
            fp.Reference().SetTextAngleDegrees(90)
            fp.Reference().SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))

    try:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    except Exception as e:
        print("zone fill failed:", e)
    # JLCPCB order-number placeholder on the back silkscreen (choose "Order Number: Specify Position" when ordering)
    t = pcbnew.PCB_TEXT(board)
    t.SetText("JLCJLCJLCJLC")
    t.SetLayer(pcbnew.B_SilkS)
    t.SetPosition(pcbnew.VECTOR2I_MM(62.0, 8.5))
    t.SetTextSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
    t.SetTextThickness(mm(0.15))
    t.SetMirrored(True)
    board.Add(t)

    board.BuildConnectivity()
    try:
        print("unconnected (ratsnest) items:", board.GetConnectivity().GetUnconnectedCount(True))
    except Exception:
        pass
    for fp in heads[:1]:
        bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        print("CAN header J6: pins at x=%.2f, courtyard x %.2f..%.2f (board edge at 112)" % (pin_x / 1e6, bb.GetLeft() / 1e6, bb.GetRight() / 1e6))
    pcbnew.SaveBoard(OUT, board)
    print("saved", OUT)


if __name__ == "__main__":
    main()
