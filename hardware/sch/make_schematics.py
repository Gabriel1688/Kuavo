"""
Generate the KiCad schematics for the PDB and the bulkhead panel from the netlist tables in each
board's make_board.py, so the schematic and the board always come from the same source.

    python3 -I make_schematics.py            (plain Python; reads the KiCad symbol libraries)

Writes pdb/pdb.kicad_sch and panel/panel.kicad_sch. One sheet per board, every connection made with
global net labels on short pin stubs (local labels would get a '/' sheet prefix and fail the board parity check) (a netlist schematic, not a hand-drawn one). Symbols are copied from
the KiCad libraries into the file, so it opens without any library setup.
Verify afterwards with: kicad-cli sch erc, kicad-cli pcb drc --schematic-parity.
"""
import os, re, sys, types, uuid

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = os.path.join(HERE, "..", "kicad")        # hardware/kicad/<board>/
SYM_DIRS = ["/app/extensions/Library/symbols", os.path.expanduser("~/.local/share/kicad/symbols"), "/usr/share/kicad/symbols"]
SYM_DIR = next(d for d in SYM_DIRS if os.path.isdir(d))
GRID = 2.54

# footprint (lib or name fragment) -> schematic symbol and its pin numbers in order
SYMBOL_FOR = [
    ("MountingHole_5.3mm_M5_Pad", "Mechanical:MountingHole_Pad"),
    ("MountingHole_3.2mm_M3_Pad", "Mechanical:MountingHole"),
    ("CP_Radial", "Device:C_Polarized"),
    ("TestPoint", "Connector:TestPoint"),
    ("LED_D5.0mm", "Device:LED"),
    ("R_Axial", "Device:R"),
    ("Fuseholder", "Device:Fuse"),
    ("D_DO-201", "Device:D_TVS"),
    ("XT30PW", "Connector_Generic:Conn_01x02"),
    ("JST_GH_SM02B", "Connector_Generic:Conn_01x02"),
    ("JST_GH_SM03B", "Connector_Generic:Conn_01x03"),
    ("TerminalBlock_5.08mm_1x02", "Connector_Generic:Conn_01x02"),
    ("TerminalBlock_5.08mm_1x03", "Connector_Generic:Conn_01x03"),
    ("JST_XH", "Connector_Generic:Conn_01x02"),
]

BOARDS = {
    "pdb": dict(
        title="PDB: 48V 5-channel power distribution, rev 10",
        rows=[["J_IN_POS", "J_IN_NEG", "C1", "C2", "TP_IN", "TP_GND1", "LED1", "R1"],
              ["F1", "F2", "F3", "F4", "F5", "R_GND"],
              ["D1", "D2", "D3", "D4", "D5"],
              ["J1", "J2", "J3", "J4", "J5"],
              ["J6", "J7", "J8", "J9", "J10", "J11"],
              ["H1", "H2", "H3", "H4"]],
        notes=["Each channel: +48V -> Fn (15A) -> CHn -> Jn XT30 pin 1; Dn 1.5KE56CA from CHn to GND.",
               "J6..J10 = CAN ports 1..5 (motors, pins 1-2 only), J11 = port 6 (gateway, pins 1-3).",
               "GH pin order: motor ports J6..J10 (2-pin) 1 CAN_H, 2 CAN_L; gateway port J11 (3-pin) 1 CAN_H, 2 CAN_L, 3 CAN_GND.",
               "R_GND bonds CAN_GND to GND once. R1 + LED1: bus-live indicator and capacitor bleed.",
               "No termination on the board: 120R at the E810 terminal and on the farthest motor."]),
    "panel": dict(
        title="Bulkhead panel: 24V IMU feed + 3 CAN channels, rev 7",
        rows=[["J_24V_EXT", "J_24V_INT", "R_GND3"],
              ["J_CAN1_EXT", "J_CAN2_EXT", "J_CAN3_EXT"],
              ["J_CAN1_INT", "J_CAN2_INT", "J_CAN3_INT"],
              ["MH1", "MH2", "MH3", "MH4"]],
        notes=["48V does not pass through this PCB: two M5 feed-through studs in the wall beside it.",
               "External 5.08 mm blocks (wall side): 24V pins 1 +24V, 2 GND; CAN pins 1 CAN_L, 2 CAN_H, 3 GND.",
               "Internal headers (inside): XH2.54 for the IMU 24V, JST GH 1.25 mm 3-pin CAN, SMT (1 CAN_H, 2 CAN_L, 3 GND), same order as the terminal blocks.",
               "CAN1 -> PDB1, CAN2 -> PDB2, CAN3 -> IMU (LPMS-IG1) with the E810-DTU on its external side.",
               "R_GND3 is the single bond between the CAN3 ground and the 24V return."]),
}


def load_parts(board):
    """PARTS table from <board>/make_board.py without pcbnew."""
    sys.modules["pcbnew"] = types.SimpleNamespace(FromMM=lambda v: int(round(v * 1e6)))
    src = open(os.path.join(KICAD, board, "make_board.py")).read()
    ns = {"__name__": "make_board", "__file__": os.path.join(KICAD, board, "make_board.py")}
    exec(src, ns)
    return ns["PARTS"]


def balanced(s, i):
    d, j, q = 0, i, False
    while True:
        c = s[j]
        if c == '"' and s[j - 1] != "\\":
            q = not q
        if not q:
            if c == "(":
                d += 1
            elif c == ")":
                d -= 1
                if d == 0:
                    return s[i:j + 1]
        j += 1


_lib_cache = {}


def lib_symbol(lib_id):
    """(raw symbol block renamed to lib_id, [(number, x, y, angle)] pin connection points in symbol coords)."""
    if lib_id in _lib_cache:
        return _lib_cache[lib_id]
    lib, name = lib_id.split(":")
    s = open(os.path.join(SYM_DIR, lib + ".kicad_sym")).read()
    i = s.find(f'(symbol "{name}"')
    if i < 0:
        sys.exit(f"symbol {lib_id} not found")
    blk = balanced(s, i)
    if "(extends " in blk:
        sys.exit(f"{lib_id} is a derived symbol; pick a base symbol")
    blk = blk.replace(f'(symbol "{name}"', f'(symbol "{lib_id}"', 1)
    pins = [(n, float(x), float(y), int(a)) for x, y, a, n in
            re.findall(r'\(pin \w+ \w+\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\)\s*\(length [\d.]+\).*?\(number "([^"]+)"', blk, re.S)]
    _lib_cache[lib_id] = (blk, pins)
    return _lib_cache[lib_id]


def uid(*parts):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "kuavo-hw/" + "/".join(parts)))


def q(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def symbol_for(fp_lib, fp_name):
    for frag, sym in SYMBOL_FOR:
        if frag in fp_name or frag == fp_lib:
            return sym
    sys.exit(f"no symbol mapping for {fp_lib}:{fp_name}")


def gen(board):
    cfg = BOARDS[board]
    parts = load_parts(board)
    placed = [r for row in cfg["rows"] for r in row]
    missing = set(parts) - set(placed)
    extra = set(placed) - set(parts)
    if missing or extra:
        sys.exit(f"{board}: rows do not match PARTS. missing={sorted(missing)} extra={sorted(extra)}")
    root = uid(board, "sheet")
    out, libs = [], {}
    x0, y0, dx, dy = 12 * GRID, 16 * GRID, 12 * GRID, 14 * GRID
    for ri, row in enumerate(cfg["rows"]):
        for ci, ref in enumerate(row):
            lib, fpname, value, pins_net = parts[ref]
            sym = symbol_for(lib, fpname)
            blk, pins = lib_symbol(sym)
            libs[sym] = blk
            sx, sy = x0 + ci * dx, y0 + ri * dy
            su = uid(board, ref)
            in_bom = "no" if sym.startswith("Mechanical:") or sym == "Connector:TestPoint" else "yes"   # matches the footprints' exclude-from-BOM attribute
            out.append(f'''	(symbol
		(lib_id {q(sym)})
		(at {sx:.2f} {sy:.2f} 0)
		(unit 1)
		(exclude_from_sim no)
		(in_bom {in_bom})
		(on_board yes)
		(dnp no)
		(uuid {q(su)})
		(property "Reference" {q(ref)}
			(at {sx + 3.81:.2f} {sy - 6.35:.2f} 0)
			(effects (font (size 1.27 1.27)) (justify left))
		)
		(property "Value" {q(value)}
			(at {sx + 3.81:.2f} {sy + 6.35:.2f} 0)
			(effects (font (size 1.27 1.27)) (justify left))
		)
		(property "Footprint" {q(f"{lib}:{fpname}")}
			(at {sx:.2f} {sy:.2f} 0)
			(effects (font (size 1.27 1.27)) (hide yes))
		)
		(property "Datasheet" ""
			(at {sx:.2f} {sy:.2f} 0)
			(effects (font (size 1.27 1.27)) (hide yes))
		)''')
            for n, _, _, _ in pins:
                out.append(f'		(pin {q(n)}\n			(uuid {q(uid(board, ref, "pin", n))})\n		)')
            out.append(f'''		(instances
			(project {q(board)}
				(path {q("/" + root)}
					(reference {q(ref)})
					(unit 1)
				)
			)
		)
	)''')
            for n, px, py, ang in pins:              # symbol coords: y up; sheet: y down
                cx, cy = sx + px, sy - py
                net = pins_net.get(n)
                if not net:
                    out.append(f'	(no_connect\n		(at {cx:.2f} {cy:.2f})\n		(uuid {q(uid(board, ref, "nc", n))})\n	)')
                    continue
                outward = (ang + 180) % 360        # pin angle points at the body; the stub leaves the other way
                ox, oy = {0: (1, 0), 180: (-1, 0), 90: (0, -1), 270: (0, 1)}[outward]   # sheet directions
                L = 1.5 * GRID
                ex, ey = cx + ox * L, cy + oy * L
                out.append(f'''	(wire
		(pts
			(xy {cx:.2f} {cy:.2f}) (xy {ex:.2f} {ey:.2f})
		)
		(stroke (width 0) (type default))
		(uuid {q(uid(board, ref, "wire", n))})
	)''')
                lab_ang, just = {(1, 0): (0, "left bottom"), (-1, 0): (180, "right bottom"),
                                 (0, -1): (90, "left bottom"), (0, 1): (270, "right bottom")}[(ox, oy)]
                out.append(f'''	(global_label {q(net)}
		(shape passive)
		(at {ex:.2f} {ey:.2f} {lab_ang})
		(effects (font (size 1.27 1.27)) (justify {just}))
		(uuid {q(uid(board, ref, "label", n))})
		(property "Intersheetrefs" "${{INTERSHEET_REFS}}"
			(at {ex:.2f} {ey:.2f} 0)
			(effects (font (size 1.27 1.27)) (hide yes))
		)
	)''')
    for i, line in enumerate(cfg["notes"]):
        out.append(f'''	(text {q(line)}
		(exclude_from_sim no)
		(at {x0:.2f} {y0 + len(cfg["rows"]) * dy - 2 * GRID + i * 2 * GRID:.2f} 0)
		(effects (font (size 1.5 1.5)) (justify left bottom))
		(uuid {q(uid(board, "note", str(i)))})
	)''')
    sch = f'''(kicad_sch
	(version 20231120)
	(generator "kuavo_make_schematics")
	(generator_version "8.0")
	(uuid {q(root)})
	(paper "A3")
	(title_block
		(title {q(cfg["title"])})
		(date "2026-12-10")
		(rev {q(cfg["title"].rsplit(" ", 1)[-1])})
		(comment 1 "Generated by sch/make_schematics.py from kicad/{board}/make_board.py")
	)
	(lib_symbols
{chr(10).join(libs[k] for k in sorted(libs))}
	)
{chr(10).join(out)}
	(sheet_instances
		(path "/"
			(page "1")
		)
	)
)
'''
    path = os.path.join(KICAD, board, f"{board}.kicad_sch")
    open(path, "w").write(sch)
    print(f"{board}: {len(placed)} symbols, {len(libs)} library symbols -> {path}")


if __name__ == "__main__":
    for b in sys.argv[1:] or BOARDS:
        gen(b)
