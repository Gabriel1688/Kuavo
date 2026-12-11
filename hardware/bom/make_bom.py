"""
BOM generator for the PDB and the bulkhead panel.

    python3 -I make_bom.py

Reads the netlist tables (make_board.py of each board, the same source as the boards and the
schematics), groups the parts by footprint and value, looks each group up in the PART_DB below for the
orderable part, and writes:
    ../kicad/pdb/pdb_bom.csv, ../kicad/panel/panel_bom.csv   per-board BOMs, one line per orderable part
    bom.md                                    combined purchasing list for the whole system:
                                              2 x PDB + 1 x panel + spares + the off-board hardware
Footprints with no net (mounting holes) and test points are listed as hardware, not as BOM lines.
"""
import csv, os, sys, types
from collections import OrderedDict

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = os.path.join(HERE, "..", "kicad")        # hardware/kicad/<board>/
SYSTEM = {"pdb": 2, "panel": 1}        # boards built

# key: a fragment of the footprint name -> orderable part
PART_DB = {
    "CP_Radial_D16.0mm_P7.50mm": dict(part="1000uF 63V, Ø16×25 mm, 7.5 mm pitch, 105°C low-impedance long-life (KYA series)", mfr="NCC / Nippon Chemi-Con EKYA630ELL102ML25S", lcsc="C515859", spare=2),
    "Fuseholder_Clip-6.3x32mm": dict(part="Littelfuse 122-series PCB fuse clip for 6.35×32 mm fuse, straight leads, ear end-stop, 30 A max", mfr="Littelfuse 0122 0088Z (122 088), BeCu tin-plated", lcsc="C206903",
                                     per=2, spare=2),  # 2 clips per fuse; two Ø1.98 legs on 7.62 mm in line with the fuse (board: Ø2.0 holes). Not the 102 series (15 A max)
    "D_DO-201AD": dict(part="Bidirectional TVS 1.5KE56CA, DO-201AD, 47.8 V standoff, 53.2 V min breakdown, 77 V clamp at 19.7 A", mfr="Littelfuse", lcsc="C1973354", spare=2),
    "AMASS_XT30PW-M": dict(part="XT30PW-M30.G.Y horizontal board-mount male, 3 mm pins, yellow", mfr="AMASS", lcsc="C431092", spare=2),
    "JST_GH_SM02B": dict(part="JST GH 1.25 mm 2-pin side-entry SMT header, 1 A, latching; motor ports, pin 1 CAN_H, 2 CAN_L (matches the DM motor socket, H left); hand-solderable with a fine tip and flux", mfr="JST SM02B-GHS-TB(LF)(SN)", lcsc="Taobao (genuine JST, ~¥0.5)", spare=4),
    "JST_GH_SM03B": dict(part="JST GH 1.25 mm 3-pin side-entry SMT header, 1 A, latching; gateway and panel ports, pin 1 CAN_H, 2 CAN_L, 3 CAN_GND", mfr="JST SM03B-GHS-TB(LF)(SN)", lcsc="Taobao (genuine JST, ~¥0.5)", spare=3),
    "LED_D5.0mm": dict(part="5 mm water-clear ultra-bright pure green LED (InGaN), bus-live indicator; visible at the 3 mA the bleeder resistor allows", mfr="MEIHUA MHL5013UGTC", lcsc="C7470870", spare=2),
    "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical|15k": dict(part="15 kΩ 1/2 W 1% metal film axial, D2.7 × L6.2 mm, vertical mount", mfr="VO (翔胜) MF1/2WS-15K±1%-OT52", lcsc="C601870", spare=2),
    "R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical|0R": dict(part="0 Ω 1/4 W axial jumper (or wire link)", mfr="generic", lcsc="search 0R 1/4W axial", spare=2),
    "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal|0R": dict(part="0 Ω 1/4 W axial jumper (or wire link)", mfr="generic", lcsc="search 0R 1/4W axial", spare=2),
    "TerminalBlock_5.08mm_1x02_Vertical": dict(part="5.08 mm 2-pin vertical pluggable header WJ2EDGV-5.08-2P (300 V 10 A) + screw plug WJ2EDGK-5.08-2P; Kangnex drawing: 1.0 mm square pins, 1.6 mm PCB holes, 10.16 x 12.2 mm body, 7.8 to 8.3 mm tall (flush with the outer wall face at 5 mm standoff + 3 mm wall)", mfr="Ningbo Kangnex", lcsc="C8461 header + C71370 plug", spare=1, unit="set"),
    "TerminalBlock_5.08mm_1x03_Vertical": dict(part="5.08 mm 3-pin vertical pluggable header WJ2EDGV-5.08-3P (300 V 10 A) + screw plug WJ2EDGK-5.08-3P (450 V 20 A); Kangnex drawing: 1.0 mm square pins, 1.6 mm PCB holes, 15.24 x 12.2 mm body, 7.8 to 8.3 mm tall", mfr="Ningbo Kangnex", lcsc="C8438 header + C71371 plug", spare=1, unit="set"),
    "JST_XH_S2B-XH-A": dict(part="XH2.54 2-pin right-angle (side-entry) header S2B-XH-A(LF)(SN), no boss, 9.8 mm mounting height; with XHP-2 housing + 2 SXH crimp pins", mfr="JST", lcsc="C157931 header; search XHP-2 housing, SXH-001T-P0.6 pins", spare=1, unit="set"),
    "MountingHole_5.3mm_M5_Pad": dict(part="M5 PCB lug terminal (plated Ø5.3 mm hole, no component): the OT-10-5 cable lug (two on PDB1: in from the capacitor bank, out to PDB2) is held by the AOFENG M5 × 16 bolt C5341527 and M5 flange nut C5138823 listed under Mechanical", mfr="-", lcsc="-", spare=0, unit="pos", hardware=True),
    "MountingHole_3.2mm_M3_Pad": dict(part="M3 mounting hole", hardware=True, skip=True),
    "TestPoint_THTPad": dict(part="2.54 mm single pin (breakaway header, 0.64 mm square pin) in a 1.0 mm plated hole", mfr="generic", lcsc="search 2.54mm pin header", spare=0, hardware=True),
}

# board-level consumables that are not footprints, per board
BOARD_EXTRA = {
    "pdb": [
        ("Fuse", "15 A time-delay ceramic 6.35×32 mm, 250 Vac / 125 Vdc, 10 kA DC interrupting", "EATON BK/MDA-15-R", "C3157163", 5, 2, "pc"),
        ('Mechanical', 'M3 × 12 mm female-female (through-threaded) hex standoff, brass, PCB to mounting surface; the back-side fuses and XT30s need ≥12 mm, go taller if the surface is uneven. Alternate: nylon HIWA HP-12M3*12, C123697', 'Shuntian M3*12 brass hollow hex standoff', 'C551332', 4, 2, 'pc'),
        ('Mechanical', 'M3 × 6 mm pan-head Phillips machine screw, nickel-plated steel, one each side of each standoff (board side and mounting-surface side)', 'Shuntian PM3X6', 'C357543', 8, 4, 'pc'),
        ('Mechanical', 'M5 × 16 mm 304 stainless hex bolt with captive spring + flat washer (GB9074.17 three-piece), clamps one or two OT-10-5 cable lugs onto the M5 pad from the top (J_IN_POS, J_IN_NEG; PDB1 carries two, stack 12.1 mm, 3.9 mm thread left); M5 × 12 version C5341542 also fits but leaves only ~1.4 mm of thread past the nut', 'AOFENG GB9074.17 M5-0.8X16 304 A2-70', 'C5341527', 2, 2, 'pc'),
        ('Mechanical', 'M5 304 stainless flange nut (integral washer face, 7.8 mm A/F, 4.8 mm tall) under the board; replaces the loose flat washer. Plain DIN934 nut C5210346 + flat washer is the alternative', 'AOFENG DIN6923 M5-0.8 304', 'C5138823', 2, 2, 'pc'),
        ("Mechanical", "Heat-shrink Ø10 mm over the OT-10-5 lug barrels (4 on PDB1, 2 on PDB2)", "generic", "already owned", 3, 0, "pc"),
    ],
    "panel": [
        ("Mechanical", "M3 × 5 + 6 mm male-female hex nylon (PA66) standoff, 5.5 mm across flats: 6 mm male stud through the 3 mm wall (nut outside) or into a blind M3 boss, 5 mm body sets the PCB gap, female end takes the board-side screw. (A female-female 5 mm standoff such as HIWA HP-5 C123700 does not work here: screws from both sides meet inside the body.)", "HIWA TP-5 (M3X5+6)", "C118179, MOQ 20", 4, 2, "pc"),
        ("Mechanical", "M3 × 6 mm pan-head Phillips machine screw, nickel-plated steel, board side into the standoff female end (4.4 mm engagement)", "Shuntian PM3X6", "C357543", 4, 4, "pc"),
        ("Mechanical", "M3 nylon hex nut on the standoff stud outside the wall (wall with through holes; not needed with blind bosses)", "HIWA PN-3", "C115937", 4, 4, "pc"),
    ],
}

# off-board, system-level hardware (from Section 3A of the PDB document and Section 3 of the panel document)
SYSTEM_EXTRA = [
    ("Main protection", "60 A 58 VDC bolt-in MIDI fuse 142.5631.5602 (not 153.5631.5602 = 32 V)", "Littelfuse", "C3662332 (17 in stock at the time of writing, long lead time: order all 3 now)", 1, 2, "pc"),
    ("Main protection", "M5 MIDI fuse holder 04980900ZXT, with cover", "Littelfuse", "C427662", 1, 0, "pc"),
    ("Energy bleed", "ePower-Board power dump module, 51 V on / 50 V off, input < 50 VDC", "ZeroErr", "already owned (Taobao 921276660418)", 1, 0, "pc"),
    ("Energy bleed", "Brake resistor 5 Ω 300 W aluminium-housed, bolted to metal", "generic", "already owned", 1, 0, "pc"),
    ("Energy bleed", "Bus capacitor bank: 22 000 µF 63 V screw-terminal can, Ø36 × 105 mm, 105 °C, 14.7 A ripple @ 10 kHz, 22 mΩ ESR, across DC+ / DC− at the brake module", "KEMET ALS81A223DF063", "C6858372", 1, 0, "pc"),
    ("Energy bleed", "Bleeder for the capacitor bank: two 1 kΩ 5 W cement resistors in series (2 kΩ, ~1.2 W at 48 V, bank below 10 V in ~70 s), in heat-shrink, across the can terminals", "CCO CR-L5W-1KΩ 5% P", "C334294", 2, 0, "pc"),
    ('48V pass-through', "Snap bushing for the 48V cable pair through the wall: KSS SB16 (nylon 66 snap-in, 15.9 mm / 5/8 in panel hole, 12.7 mm bore, panels up to 3.2 mm) for two Ø6 mm 8AWG silicone cables. Sold as a pack of 100; on LCSC it is a back-order item like every grommet there. RS PRO 241-4596 (C53899582, 16 mm hole, 12 mm cable) is the same fit at ten times the price. The 48V junction is the capacitor bank's screw terminals; no panel hardware", 'KSS SB16', 'already owned', 1, 0, 'pack'),
    ("48V trunk", "8AWG silicone cable, red + black, PSU → fuse → capacitor bank terminals (8AWG so the trunk takes the same OT-10-5 lug as the branches; 50 A on a short 200 °C silicone run)", "generic", "already owned", 1, 0, "m each"),
    ("48V trunk", "OT-10-5 ring lug (8AWG, M5): fuse holder and capacitor terminals (OT-10-6 if the KEMET terminal thread is M6)", "generic", "already owned", 4, 0, "pc"),
    ("48V branches", "8AWG silicone cable, red + black: capacitor terminals → grommet → PDB1, then a short pair PDB1 → PDB2 (daisy chain; the first leg carries the full 50 A)", "generic", "already owned", 2, 0, "m each"),
    ("48V branches", "OT-10-5 ring lug (8AWG, M5): 2 at the capacitor terminals, 2 + 2 at PDB1 (in, out), 2 at PDB2", "generic", "already owned (Taobao)", 8, 0, "pc"),
    ("Brake module cable", "16AWG silicone, DC+ / DC− / PE, short", "generic", "already owned", 1, 0, "m"),
    ("PE bond", "M4 ring lug + screw, module PE to the chassis wall", "hardware", "", 1, 0, "set"),
    ("CAN gateways", "E810-DTU (CAN to Ethernet), one per bus", "EBYTE", "already owned", 3, 0, "pc"),
    ("CAN termination", "120 Ω 1/4 W resistor: one in each E810 terminal, one in the IG1 M12 breakout; CAN1/CAN2 far ends use the DM motor terminator option", "generic", "already owned", 4, 0, "pc"),
    ("IMU harness", "M12 8-pin A-coded female cable for the LPMS-IG1", "generic", "already owned", 1, 0, "pc"),
    ("CAN harness", "GH 1.25 mm 2-pin housing GHR-02V-S, both ends of the 10 motor leads (pin 1 CAN_H, 2 CAN_L at both ends: straight lead). A pre-crimped double-ended GH1.25 2P lead replaces 2 housings + 4 terminals per lead", "JST GHR-02V-S", "Taobao (genuine JST), or 10 pre-crimped GH1.25 2P leads", 20, 4, "pc"),
    ("CAN harness", "GH 1.25 mm 3-pin housing GHR-03V-S: both ends of the 2 PDB-to-panel leads (straight, H L GND) and the panel end of the IMU lead = 5. A pre-crimped double-ended GH1.25 3P lead replaces 2 housings + 6 terminals per lead", "JST GHR-03V-S", "Taobao (genuine JST), or pre-crimped GH1.25 3P leads", 5, 3, "pc"),
    ("CAN harness", "GH crimp terminal SSHL-002T-P0.2, 26 to 30 AWG (0.05 to 0.13 mm²): 2 per 2-pin housing, 3 per 3-pin housing = 55; none needed for leads bought pre-crimped", "JST SSHL-002T-P0.2", "Taobao (genuine JST)", 55, 20, "pc"),
]

# mechanical parts of the system that are not electrical components
MECHANICAL = [
    ("PCB", "PDB printed circuit board, 112 × 67 mm, 2-layer FR4 1.6 mm, 1 oz copper, HASL", "JLCPCB", "fab minimum", 2, 3, "pc"),
    ("PCB", "Bulkhead panel printed circuit board, 94 × 40 mm, 2-layer FR4 1.6 mm, 1 oz copper", "JLCPCB", "fab minimum", 1, 4, "pc"),
    ("Main fuse", "M4 × 10 screw + nut + washer to mount the MIDI fuse holder 04980900ZXT (two holes)", "hardware", "", 2, 0, "set"),
    ("Brake resistor", "M4 × 12 screws + nuts to bolt the 300 W aluminium resistor to a metal surface, plus thermal paste (module and E810 mounting are not listed: they sit beside the R4850G2, outside this BOM)", "hardware", "", 2, 0, "set"),
    ("Capacitor bank", "Mounting clamp for one Ø36 mm screw-terminal can (vertical clamp ring or saddle clamp). Its two screw terminals are the 48V junction with three lugs each (two 8AWG, one 16AWG): the supplied terminal screws need ≥8 mm free thread, otherwise longer screws of the same thread (M5 or M6 per the KEMET datasheet)", "hardware", "search 36mm capacitor clamp", 1, 0, "set"),
    ("Cable management", "Cable ties 2.5 × 100 mm and adhesive tie mounts along the 48 V and CAN runs", "generic", "already owned", 1, 0, "bag"),
    ("Cable management", "Heat-shrink Ø10 mm (8AWG OT-10-5 barrels)", "generic", "already owned", 1, 0, "m"),
    ("Cable management", "Cable labels for CH1 to CH5, CAN 1 to 6 and PDB1 / PDB2", "generic", "already owned", 1, 0, "set"),
]


def load_parts(board):
    sys.modules["pcbnew"] = types.SimpleNamespace(FromMM=lambda v: int(round(v * 1e6)))
    path = os.path.join(KICAD, board, "make_board.py")
    ns = {"__name__": "make_board", "__file__": path}
    exec(open(path).read(), ns)
    return ns["PARTS"]


def lookup(fpname, value):
    for key, rec in PART_DB.items():
        frag, _, val = key.partition("|")
        if frag in fpname and (not val or value.startswith(val)):
            return key, rec
    sys.exit(f"no PART_DB entry for {fpname} / {value}")


def board_bom(board):
    """OrderedDict key -> dict(category, refs, part, mfr, lcsc, qty_per_board, unit, spare_total)."""
    rows = OrderedDict()
    for ref, (lib, fpname, value, pins) in load_parts(board).items():
        key, rec = lookup(fpname, value)
        if rec.get("skip"):
            continue
        r = rows.setdefault(key, dict(refs=[], part=rec["part"], mfr=rec.get("mfr", ""), lcsc=rec.get("lcsc", ""),
                                      qty=0, unit=rec.get("unit", "pc"), spare=rec.get("spare", 0),
                                      category="Hardware" if rec.get("hardware") else "Component"))
        r["refs"].append(ref)
        r["qty"] += rec.get("per", 1)
    for cat, part, mfr, lcsc, qty, spare, unit in BOARD_EXTRA[board]:
        rows[part] = dict(refs=[], part=part, mfr=mfr, lcsc=lcsc, qty=qty, unit=unit, spare=spare, category=cat)
    return rows


def refs_str(refs):
    return ", ".join(refs)


def main():
    md = ["# Bill of materials: 48V power distribution, 2 × PDB rev 10 + 1 × bulkhead panel rev 7",
          "",
          "Generated by `bom/make_bom.py` from the netlist tables in `kicad/pdb/make_board.py` and `kicad/panel/make_board.py` (the same source as the boards and schematics). Quantities in the combined list are for the full system with spares. LCSC column: a part number where one is known, otherwise the search term to use on LCSC / 立创商城; the vendor's own listing decides the final part.",
          ""]
    combined = OrderedDict()
    for board, n_boards in SYSTEM.items():
        rows = board_bom(board)
        path = os.path.join(KICAD, board, f"{board}_bom.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["Category", "References", "Qty per board", "Unit", "Part", "Manufacturer / style", "LCSC / search"])
            for r in rows.values():
                w.writerow([r["category"], refs_str(r["refs"]), r["qty"], r["unit"], r["part"], r["mfr"], r["lcsc"]])
        md += [f"## {board.upper()} ({'per board, ' + str(n_boards) + ' boards' if n_boards > 1 else 'per board'})", "",
               "| Category | References | Qty / board | Part | Manufacturer / style | LCSC / search |", "|---|---|---|---|---|---|"]
        for r in rows.values():
            md.append(f"| {r['category']} | {refs_str(r['refs'])} | {r['qty']} {r['unit']} | {r['part']} | {r['mfr']} | {r['lcsc']} |")
            c = combined.setdefault(r["part"], dict(part=r["part"], mfr=r["mfr"], lcsc=r["lcsc"], unit=r["unit"], qty=0, spare=0, used=[]))
            c["qty"] += r["qty"] * n_boards
            c["spare"] = max(c["spare"], r["spare"])
            c["used"].append(f"{board} ×{n_boards}" if n_boards > 1 else board)
        md.append("")
    md += ["## Combined purchasing list", "", "Board-mounted parts for 2 × PDB + 1 × panel, then the off-board hardware.", "",
           "| Part | Used on | Needed | Spares | Order | Manufacturer / style | LCSC / search |", "|---|---|---|---|---|---|---|"]
    for c in combined.values():
        md.append(f"| {c['part']} | {', '.join(c['used'])} | {c['qty']} {c['unit']} | {c['spare']} | **{c['qty'] + c['spare']} {c['unit']}** | {c['mfr']} | {c['lcsc']} |")
    md += ["", "### Off-board system hardware", "", "| Category | Part | Needed | Spares | Order | Manufacturer | LCSC / search |", "|---|---|---|---|---|---|---|"]
    for cat, part, mfr, lcsc, qty, spare, unit in SYSTEM_EXTRA:
        md.append(f"| {cat} | {part} | {qty} {unit} | {spare} | **{qty + spare} {unit}** | {mfr} | {lcsc} |")
    md += ["", "### Mechanical parts", "", "| Category | Part | Needed | Spares | Order | Source | Notes |", "|---|---|---|---|---|---|---|"]
    for cat, part, mfr, lcsc, qty, spare, unit in MECHANICAL:
        md.append(f"| {cat} | {part} | {qty} {unit} | {spare} | **{qty + spare} {unit}** | {mfr} | {lcsc} |")
    md += ["", "Wall machining (not a part): the wall is 3 mm thick. Four M3 holes or bosses and the five cutouts of the panel's cutout table, plus one Ø15.9 mm (5/8 in; a 16 mm drill is fine) hole for the 48V cable pair's SB16 snap bushing, 22 mm left of the PCB."]
    open(os.path.join(HERE, "bom.md"), "w").write("\n".join(md) + "\n")
    print("wrote bom.md and the per-board CSVs")


if __name__ == "__main__":
    main()
