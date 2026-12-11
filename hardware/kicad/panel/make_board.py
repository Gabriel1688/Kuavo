"""
Build panel.kicad_pcb (bulkhead pass-through board) from a netlist table, run ../../pcb/panel_layout.py on
it and route the 24V pair, the three CAN channels and the R_GND3 bond. Run with the Flatpak KiCad's Python:

    kicad-python make_board.py          (wrapper in ~/.local/bin)

Overwrites panel.kicad_pcb in this folder. No schematic is generated.
"""
import os, sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.abspath(os.path.join(HERE, "..", ".."))
LAYOUT = os.path.join(HW, "pcb", "panel_layout.py")
OUT = os.path.join(HERE, "panel.kicad_pcb")
PROJ_LIB = os.path.join(HERE, "panel.pretty")
SYS_LIB = next(d for d in ("/app/extensions/Library/footprints",
                           os.path.expanduser("~/.local/share/kicad/footprints"),
                           "/usr/share/kicad/footprints") if os.path.isdir(d))
mm = pcbnew.FromMM

NETS = ["+24V", "GND_24V"] + [f"CAN{n}_{s}" for n in (1, 2, 3) for s in ("L", "H", "GND")]

PARTS = {
    "J_24V_EXT": ("panel", "TerminalBlock_5.08mm_1x02_Vertical_Pluggable", "24V IN", {"1": "+24V", "2": "GND_24V"}),
    "J_24V_INT": ("Connector_JST", "JST_XH_S2B-XH-A_1x02_P2.50mm_Horizontal", "24V IMU", {"1": "+24V", "2": "GND_24V"}),
    "R_GND3": ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal", "0R", {"1": "GND_24V", "2": "CAN3_GND"}),
}
for n in range(1, 5):
    PARTS[f"MH{n}"] = ("MountingHole", "MountingHole_3.2mm_M3_Pad", "M3", {})
for n in (1, 2, 3):
    dest = {1: "PDB1", 2: "PDB2", 3: "IMU"}[n]
    PARTS[f"J_CAN{n}_EXT"] = ("panel", "TerminalBlock_5.08mm_1x03_Vertical_Pluggable", f"CAN{n} EXT",
                              {"1": f"CAN{n}_H", "2": f"CAN{n}_L", "3": f"CAN{n}_GND"})
    PARTS[f"J_CAN{n}_INT"] = ("Connector_JST", "JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal", f"CAN{n} {dest}",
                              {"1": f"CAN{n}_H", "2": f"CAN{n}_L", "3": f"CAN{n}_GND"})


def load_fp(lib, name):
    path = PROJ_LIB if lib == "panel" else os.path.join(SYS_LIB, lib + ".pretty")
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


def via(board, pos, net):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pos)
    v.SetDrill(mm(0.4))
    v.SetWidth(mm(0.8))
    v.SetNet(board.FindNet(net))
    board.Add(v)


def V(x, y):
    return pcbnew.VECTOR2I(int(x), int(y))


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

    src = open(LAYOUT).read().split("\nif check_geometry():")[0]
    ns = {"__name__": "panel_layout", "__file__": LAYOUT}
    exec(src, ns)
    if not ns["check_geometry"]():
        sys.exit("layout geometry check failed")
    ns["build"](board, pcbnew)

    F, B = pcbnew.F_Cu, pcbnew.B_Cu
    W = 0.4

    # 24V: the two pins mirror between the top block and the bottom header, so one net per layer
    for net, layer in (("+24V", F), ("GND_24V", B)):
        a, b = pad_pos(board, "J_24V_EXT", net), pad_pos(board, "J_24V_INT", net)
        track(board, a, V(a.x, a.y + mm(6)), W, layer, net)
        track(board, V(a.x, a.y + mm(6)), V(b.x, b.y - mm(3)), W, layer, net)
        track(board, V(b.x, b.y - mm(3)), b, W, layer, net)

    # CAN channels. The GH header's pads are on the back (B.Cu) only, so every run ends on the back; the
    # terminal-block pads are through-hole and accept either layer. Both connectors carry H, L, GND in pin
    # order. If the header's pins sit in the same left-to-right order as the block, three runs on the back.
    # If the order is mirrored (the flipped footprint), the middle net goes straight down on the back and the
    # two outer nets swap sides: one crosses on the front and drops to the back above the header, the other
    # goes down on the front, crosses below the first crossing and drops to the back above its pad.
    for n in (1, 2, 3):
        ext = {s: pad_pos(board, f"J_CAN{n}_EXT", f"CAN{n}_{s}") for s in ("L", "H", "GND")}
        inn = {s: pad_pos(board, f"J_CAN{n}_INT", f"CAN{n}_{s}") for s in ("L", "H", "GND")}
        y_ext, y_int = ext["L"].y, inn["L"].y
        order_ext = sorted(ext, key=lambda k: ext[k].x)
        order_inn = sorted(inn, key=lambda k: inn[k].x)
        if order_ext == order_inn:
            for s in ("L", "H", "GND"):
                net = f"CAN{n}_{s}"
                track(board, ext[s], V(ext[s].x, y_ext + mm(4)), W, B, net)
                track(board, V(ext[s].x, y_ext + mm(4)), V(inn[s].x, y_int - mm(3)), W, B, net)
                track(board, V(inn[s].x, y_int - mm(3)), inn[s], W, B, net)
            continue
        assert order_ext == order_inn[::-1], f"CAN{n}: unexpected pin order {order_ext} vs {order_inn}"
        a, mid, c = order_ext            # a: leftmost at the block, c: rightmost
        track(board, ext[mid], inn[mid], W, B, f"CAN{n}_{mid}")
        net = f"CAN{n}_{a}"
        pa = V(inn[a].x, y_ext + mm(6))
        track(board, ext[a], pa, W, F, net)
        via(board, pa, net)
        track(board, pa, inn[a], W, B, net)
        net = f"CAN{n}_{c}"
        pc1, pc2 = V(ext[c].x, y_ext + mm(8)), V(inn[c].x, y_int - mm(3))
        track(board, ext[c], pc1, W, F, net)
        track(board, pc1, pc2, W, F, net)
        via(board, pc2, net)
        track(board, pc2, inn[c], W, B, net)

    # R_GND3: GND_24V side to the XH GND pin, CAN3_GND side to the CAN3 header GND pin, both on the back below the headers
    g24 = pad_pos(board, "R_GND3", "GND_24V")
    xh = pad_pos(board, "J_24V_INT", "GND_24V")
    track(board, g24, V(xh.x, g24.y), W, B, "GND_24V")
    track(board, V(xh.x, g24.y), xh, W, B, "GND_24V")
    c3 = pad_pos(board, "R_GND3", "CAN3_GND")
    hg = pad_pos(board, "J_CAN3_INT", "CAN3_GND")
    track(board, c3, V(hg.x - mm(1.0), c3.y), W, B, "CAN3_GND")
    track(board, V(hg.x - mm(1.0), c3.y), hg, W, B, "CAN3_GND")

    for fp in board.GetFootprints():
        if fp.GetReference().startswith("MH"):
            fp.Reference().SetVisible(False)

    # JLCPCB order-number placeholder on the back silkscreen (choose "Order Number: Specify Position" when ordering)
    t = pcbnew.PCB_TEXT(board)
    t.SetText("JLCJLCJLCJLC")
    t.SetLayer(pcbnew.B_SilkS)
    t.SetPosition(pcbnew.VECTOR2I_MM(60.0, 36.0))
    t.SetTextSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
    t.SetTextThickness(mm(0.15))
    t.SetMirrored(True)
    board.Add(t)

    board.BuildConnectivity()
    try:
        print("unconnected (ratsnest) items:", board.GetConnectivity().GetUnconnectedCount(True))
    except Exception:
        pass
    for ref in ("J_CAN1_EXT", "J_CAN1_INT", "J_24V_INT", "R_GND3"):
        fp = board.FindFootprintByReference(ref)
        print(ref, "rot", fp.GetOrientationDegrees(), "flipped", fp.IsFlipped(),
              [(p.GetNumber(), round(p.GetPosition().x / 1e6, 2), round(p.GetPosition().y / 1e6, 2)) for p in fp.Pads()])
    pcbnew.SaveBoard(OUT, board)
    print("saved", OUT)


if __name__ == "__main__":
    main()
