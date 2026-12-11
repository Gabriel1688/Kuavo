# Bulkhead Pass-Through Panel, revision 7 (48V bypasses the panel through a snap bushing, CAN/IMU-only PCB with 3-pin GH CAN headers, KiCad project built)

Changes from revision 1. The 48V path no longer goes through PCB copper, and since revision 4 it uses no bulkhead hardware at all: the capacitor bank's screw terminals outside the wall are the 48V junction, one 8AWG pair passes the wall in a rubber grommet beside the PCB, and PDB1 daisy-chains to PDB2 inside. The CAN terminal blocks sit at a 20 mm pitch so their bodies do not overlap. Revision 7 corrects the terminal-block footprints and wall cutouts to the Kangnex WJ2EDGV-5.08 drawing: 1.0 mm square pins in 1.6 mm holes (the footprint had assumed 1.3 mm), body N × 5.08 by 12.2 mm standing 7.8 to 8.3 mm tall, with the pin row 3.71 mm from the back face, so the cutout is offset 2.4 mm from the pin row toward the board centre. Revision 5 replaced the three internal CAN headers with the JST GH side-entry SMT family; revision 6 makes them 3-pin (SM03B-GHS-TB, the same part as the PDB gateway port) and sets the pin order to 1 CAN_H, 2 CAN_L, 3 GND on the headers and on the external terminal blocks alike, so every CAN lead through the panel is a straight 3-pin GH lead. Everything else from revision 1 is kept.

## 1. System Requirements & Mechanical Constraints

- **Purpose.** A passive, hand-solderable 2-layer PCB (through-hole except the three SMT GH CAN headers) mounted parallel to the inside of the chassis wall, carrying the 24V IMU feed and three CAN channels through the wall. The 48V motor power passes through the wall beside the PCB as a cable pair in a rubber grommet and never touches the PCB.
- **48V motor power (48V, 60A fused, 50A supply limit).** No studs. The junction outside the wall is the two screw terminals of the 22 000 µF capacitor bank (KEMET ALS81A223DF063), which has to sit across the bus anyway. Each terminal carries three lugs: the 8AWG from the 60A MIDI fuse (OT-10), the 16AWG to the ZeroErr brake module DC+ / DC− (bare stranded end formed into a hook under the terminal washer, or any spare M5 ring lug; its cage clamps take at most Ø1.9 mm), and the 8AWG going inside (OT-10). So the brake module and the capacitor sit on the motor side of the fuse and stay connected to the motor bus if the fuse opens. The module's PE terminal bonds to the chassis wall beside it. One 8AWG pair passes the wall through a Ø16 mm rubber grommet (GROMMET_48V, 22 mm left of the PCB) to PDB1's M5 lugs; a second short 8AWG pair runs from PDB1's lugs to PDB2 (daisy chain, two lugs per PDB1 pad, lug-to-lug under the bolt, not through PDB1's copper). 8AWG silicone carries the full 50 A supply limit on the first leg. Consequence: there is no disconnect at the wall, and PDB1 cannot be removed without unbolting PDB2's cable.
- **IMU power (24V, 300mA).** One external 5.08 mm 2-pin vertical pluggable terminal block to one internal XH2.54 2-pin right-angle header. Passive, no fuse, as decided in revision 1.
- **3 CAN channels.** Three external 5.08 mm 3-pin vertical pluggable terminal blocks (CAN_H, CAN_L, CAN_GND) to three internal JST GH 1.25 mm 3-pin side-entry SMT headers (SM03B-GHS-TB), the same part as the PDB gateway port. Each channel is a separate set of nets on the PCB. Pin order on the terminal blocks, the GH headers and the PDB gateway port alike: 1 CAN_H, 2 CAN_L, 3 GND (the CAN_GND net). Channel assignment: CAN1 to PDB1 port 6, CAN2 to PDB2 port 6, CAN3 to the IMU, which is a separate component outside this design and does not connect to a PDB.
- **PCB footprint.** 94.0 × 40.0 × 1.6 mm, 2-layer FR4, 1 oz copper is sufficient (no power on the board). Ordered as its own PCB, separate from the PDB, which keeps it inside JLCPCB's 102 × 102 mm special-price bracket. A combined V-scored panel with the PDBs was evaluated (panelization.md) and not adopted.
- **Mounting.** Four M3 holes at the corners, 5.0 mm standoffs to the inner wall face. The wall is 3 mm thick, so a top-side part must stand ≥8 mm above the PCB to reach the outer wall face. The standoffs are male-female (HIWA TP-5, M3 × 5 + 6, LCSC C118179): the 6 mm nylon stud passes through the wall and takes an M3 nylon nut on the outside (HIWA PN-3, C115937), or screws into a blind boss; the board is held by an M3 × 6 screw into the female end (Shuntian PM3X6, C357543). A female-female 5 mm standoff cannot be used with a 3 mm wall, because a screw from each side would meet inside the body.
- **Internal depth budget (limit 20.0 mm), measured from the inner wall face.**

| Path | Stack | Depth |
|---|---|---|
| PCB area | 5.0 standoff + 1.6 PCB + 9.8 tallest right-angle header (JST S2B-XH-A, LCSC listing); the GH CAN headers are 4.25 mm, the horizontal 0Ω link 2.5 mm | 16.4 mm |
| Grommet area | 8AWG cables (Ø6) leaving the grommet parallel to the wall: ≈2 grommet lip + 6 cable | ≈8 mm |

The PCB area governs, through the XH header. Both are inside the 20 mm limit. Cables leave both areas parallel to the wall, so no bend allowance is added. Trim the THT leads on the wall side of the PCB to 1.2 mm; they sit inside the 5 mm standoff gap.

### 1.1 IMU harness: LPMS-IG1 CAN (M12 8-pin A-coded) to the panel's internal connectors

The IG1 has one M12 connector carrying power and CAN with a single ground (pin 2), which its CAN transceiver uses as its reference. Inside the chassis its cable fans out to the two internal headers. The ground is bonded once, on the panel, so the harness carries no second ground conductor beside CAN_H and CAN_L. Pin numbers on the panel side follow the pin order defined above (1 CAN_H, 2 CAN_L, 3 GND), so the IMU's CAN+ (pin 3) lands on header pin 1 and CAN- (pin 4) on header pin 2.

| IG1 M12 pin | Signal (cable colour) | Panel connector / pin | Note |
|---|---|---|---|
| 1 | VIN (white) | J_24V_INT pin 1, +24V | Confirm 24V is inside the IG1's rated input range |
| 2 | GND (brown) | J_24V_INT pin 2, GND only | J_CAN3_INT pin 3 is left unwired in the harness; the bond is R_GND3 on the panel |
| 3 | CAN+ (green) | J_CAN3_INT pin 1, CAN_H | 120Ω 1/4W across pins 3 and 4 inside the M12 breakout: the IG1 has no internal terminator |
| 4 | CAN- (yellow) | J_CAN3_INT pin 2, CAN_L | |
| 5 | RES (grey) | not connected, insulated | |
| 6 | USB D- (pink) | not connected, insulated | |
| 7 | USB D+ (blue) | not connected, insulated | |
| 8 | IO EN (red) | not connected | Floating = enabled; bring to a switch to GND only if a disable function is wanted |

Ground rule for CAN3: the IMU's power return and CAN reference are the same node. On the panel, R_GND3 (0Ω, bottom side) ties the CAN3 GND net to the 24V GND net at one point, so the IMU's ground reaches the external CAN3 terminal block's GND pin through the panel.

### 1.2 External end of CAN3: EBYTE E810-DTU (CAN to Ethernet), 5-pin terminal VCC, GND, GNDA, CANH, CANL

The E810-DTU is powered from the same 24V supply as the IMU and sits outside the chassis. Its terminal exposes GNDA separately from GND: GNDA is the CAN-side ground of the converter's transceiver, isolated from the VCC/GND power pins. External terminal block pin order on the panel, all three CAN channels: 1 CAN_L, 2 CAN_H, 3 GND, mirroring the internal header.

| Panel J_CAN3_EXT pin | Net | E810-DTU terminal |
|---|---|---|
| 1 | CAN_H | CANH |
| 2 | CAN_L | CANL |
| 3 | GND (bonded to 24V GND on the panel by R_GND3) | GNDA |
| external 24V supply | +24V / 0V | VCC / GND, directly, not through the panel |

With GNDA isolated (confirmed), CAN3 has exactly one ground bond: IMU GND to 24V GND on the panel, then to GNDA. No loop exists through the 24V supply because the E810's GND and GNDA are not joined inside the unit.

Termination on CAN3: neither end has a built-in terminator. Fit a 120Ω 1/4W resistor across CANH and CANL directly in the E810's screw terminal, and a second 120Ω at the IMU end inside the M12 breakout. Two resistors on the bus, none on the panel. The same applies to the E810 units on CAN1 and CAN2: a 120Ω in each E810 terminal is the gateway-end terminator for that PDB bus.

External 24V terminal block pin order: 1 +24V, 2 GND, matching the internal XH2.54 header.

## 2. Design Architecture & Isolation

- **Top side (faces the wall).** The four vertical terminal blocks, protruding through rectangular wall cutouts. The Kangnex header body is 7.8 to 8.3 mm tall, so with the 5 mm gap and the 3 mm wall its top sits flush with the outer wall face and the WJ2EDGK plug seats on it from outside; no tall variant is needed.
- **Bottom side (faces the interior).** The four right-angle headers, pin rows at y = 26, wire exit toward the lower edge at y = 40.
- **Isolation.** The 24V nets and CAN1 are 10 mm apart at their nearest pads. CAN channels are 20 mm apart. No copper pour on either layer; each pair runs as plain tracks from its terminal block pins straight down to its header pins (16 mm). CAN_GND of each channel is a separate net on the panel. CAN1 and CAN2 meet power GND only inside their PDB through R_GND. CAN3's GND is bonded to the 24V return at one point on the panel through R_GND3 and stays independent of the PDBs.
- **No terminators.** The panel sits mid-bus on all three channels. Termination is at the far end of each bus and in each E810's terminal (Section 1.2).
- **Cross-check.** Section 5 of the PDB document lists what the two designs agree on and the open items; the lug sizes, pin order, bonding and termination there match this document.
- **Grommet.** A Ø15.9 mm (5/8 in) hole 22 mm left of the PCB with a KSS SB16 nylon snap bushing (12.7 mm bore, rated for panels up to 3.2 mm) carries the 48V 8AWG pair; it snaps in by hand, no nut. Nothing is bonded to the wall here; the two cables are insulated and the bushing only protects them from the hole edge. Keep at least 10 mm of wall between the hole and the PCB edge so the cables can bend away from the board.

## 3. Bill of Materials (hand-solder, per panel)

| Category | Component | Specification | Qty | Side / Notes |
|---|---|---|---|---|
| 48V pass-through | KSS SB16 snap bushing (扣式护线套), nylon 66 | 15.9 mm panel hole, panels to 3.2 mm, 12.7 mm bore, for two Ø6 mm 8AWG silicone cables; pack of 100, back-order on LCSC | 1 | GROMMET_48V; the 48V junction is the capacitor bank's screw terminals outside the wall, no panel hardware |
| 48V lugs, outside | OT-10-5 ring lug | 8AWG cable from the 60A fuse to the capacitor terminals | 2 | One per capacitor terminal (OT-10-6 if the KEMET terminal thread is M6) |
| PE bond | M4 ring lug and screw | 16AWG from the module's PE terminal to the chassis wall | 1 | Beside the module, outside |
| 48V lugs | OT-10-5 ring lug | 8AWG: 2 at the capacitor terminals, 2 + 2 at PDB1 (in and out), 2 at PDB2 | 8 | Three lugs per capacitor terminal (two 8AWG, one 16AWG): the terminal screw needs ≥8 mm of free thread, else a longer screw of the same thread |
| 48V hardware | M5 nyloc nut, flat washer | For the inner lug stack | 2 each | On top of the lugs |
| 24V external | 5.08 mm 2-pin vertical pluggable header + plug | Ningbo Kangnex WJ2EDGV-5.08-2P header (LCSC C8461, 300 V 10 A) + WJ2EDGK-5.08-2P plug (C71370); Kangnex drawing: 1.0 mm square pins, 1.6 mm PCB holes, body 10.16 × 12.2 mm with the pin row 3.71 mm from the back face, 7.8 to 8.3 mm tall, so the top sits flush with the outer wall face (5 mm standoff + 3 mm wall) | 1 set | Top, J_24V_EXT. Project footprint panel:TerminalBlock_5.08mm_1x02_Vertical_Pluggable (Ø1.3 holes); check against the chosen header's drawing |
| 24V internal | XH2.54 2-pin right-angle (side-entry) header, no boss | JST S2B-XH-A(LF)(SN), LCSC C157931 | 1 | Bottom, J_24V_INT. KiCad footprint Connector_JST:JST_XH_S2B-XH-A_1x02_P2.50mm_Horizontal. Not the -1 variant (locating boss, no hole in the footprint). Mates with XHP-2 housing + SXH crimp pins |
| CAN external | 5.08 mm 3-pin vertical pluggable header + plug | Ningbo Kangnex WJ2EDGV-5.08-3P header (LCSC C8438) + WJ2EDGK-5.08-3P plug (C71371, 450 V 20 A); same drawing as the 2P: 1.6 mm holes, body 15.24 × 12.2 mm, 7.8 to 8.3 mm tall | 3 sets | Top, J_CAN1_EXT to J_CAN3_EXT, pins 1 CAN_H, 2 CAN_L, 3 GND. Project footprint panel:TerminalBlock_5.08mm_1x03_Vertical_Pluggable |
| CAN internal | JST GH 1.25 mm 3-pin side-entry SMT header | JST SM03B-GHS-TB(LF)(SN), genuine part from Taobao, the same part as the PDB gateway port; pins 1 CAN_H, 2 CAN_L, 3 GND; every cable end is a GHR-03V-S housing with SSHL-002T-P0.2 terminals, or a pre-crimped GH1.25 3P lead | 3 | Bottom, J_CAN1_INT (PDB1), J_CAN2_INT (PDB2), J_CAN3_INT (IMU). KiCad library footprint Connector_JST:JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal, pads on the back only |
| Ground bond | 0Ω axial resistor, horizontal, 7.62 mm pitch (or wire link) | R_GND3, bottom side | 1 | Single-point bond CAN3 GND to 24V GND |
| CAN3 harness | 120Ω 1/4W resistor | IMU-end terminator | 1 | Inside the IG1 M12 breakout, across CAN+ and CAN- |
| Mounting | M3 × 5 + 6 male-female nylon standoff + M3 × 6 board screw + M3 nylon nut outside the wall | HIWA TP-5 C118179, Shuntian PM3X6 C357543, HIWA PN-3 C115937; Ø3.2 holes MH1 to MH4 (MountingHole_3.2mm_M3_Pad, no net) | 4 sets | PCB to inner wall; nut not needed if the wall has blind M3 bosses |

Removed from revision 1: the two PCB binding posts, the four M5 PCB lug pads, the via arrays, and the 2 oz copper requirement.

## 4. Chassis Wall Cutout Table

Coordinate frame: the PCB's top-left corner is (0, 0) with y increasing downward, the same frame the KiCad script uses. The grommet hole is outside the PCB, to its left, so it has negative x. For a CAD model with a bottom-left origin use y' = 40 − y. Add 0.5 to 1.0 mm tolerance to every cutout.

| Feature | Centre (x, y) mm | Cutout | Notes |
|---|---|---|---|
| M3 mounting holes | (5, 5), (89, 5), (5, 35), (89, 35) | Ø3.2 mm through holes (nut outside) or blind M3 bosses ≥6 mm deep | M3 × 5 + 6 male-female standoffs, 5 mm gap |
| J_24V_EXT | (16, 12.4) | 11.2 × 13.2 mm slot | 2-pin header body 10.16 × 12.2 mm; the pin row is at y = 10, the body spans y 6.3 to 18.5 |
| J_CAN1_EXT | (36, 12.4) | 16.2 × 13.2 mm slot | 3-pin header body 15.24 × 12.2 mm, same offset |
| J_CAN2_EXT | (56, 12.4) | 16.2 × 13.2 mm slot | 20 mm pitch |
| J_CAN3_EXT | (76, 12.4) | 16.2 × 13.2 mm slot | |
| GROMMET_48V | (−22, 20) | Ø15.9 mm hole (16 mm drill is fine) | KSS SB16 snap bushing for the two 8AWG cables; any position with ≥10 mm of wall to the PCB edge works |

The script prints this table on every run, so it cannot drift from the placements.

## 5. KiCad project and layout script

The board exists as a KiCad 10 project in `kicad/panel/`, built and verified with the same Flatpak KiCad and wrappers as the PDB:

- `panel.kicad_pro`, `panel.kicad_pcb`: the project and the finished board (13 footprints, all nets connected, DRC: 0 errors, 0 warnings, 0 unconnected items). Pad 4 of each CAN header carries the `unconnected-(…)` net name KiCad gives a no-connect pin, so the parity check is clean.
- `panel.pretty/`: project footprints. The two vertical pluggable 5.08 mm terminal-block headers (the KiCad library only has the horizontal screw type). The GH CAN header comes from the KiCad library (Connector_JST). `fp-lib-table` registers the project library as `panel`.
- `make_board.py`: builds the board from scratch. It holds the netlist as a table (nets +24V, GND_24V, CANn_L, CANn_H, CANn_GND for n = 1..3), loads the footprints, runs `panel_layout.py` for outline and placement, then routes the 24V pair, the three CAN channels and the two R_GND3 links with 0.4 mm tracks and saves. Re-run it after any change to the layout script:

```bash
cd hardware/kicad/panel && kicad-python make_board.py && kicad-cli pcb drc --severity-all --exit-code-violations -o drc.json --format json panel.kicad_pcb
```

- `drc.json`, `render_top.png`, `render_bottom.png`: the last DRC report (run with the schematic-parity check) and 3D renders of the wall side and the inside.
- `../mechanical/mechanical.md`, `../mechanical/mechanical_pdb.svg`, `../mechanical/mechanical_panel.svg`, `../mechanical/mechanical.pdf`: the mechanical document (support holes, lug holes, connector edges, heights, wall machining), drawings generated by `../mechanical/mechanical_svg.py` from `../pcb/*_layout.py`.
- `panel.kicad_sch`, `panel_schematic.pdf`: the schematic, generated by `sch/make_schematics.py` from the same netlist table that builds the board, with the library symbols embedded so it opens without library setup. It is a netlist schematic: one sheet, every pin on a short stub with a global net label, and the design notes as text. ERC: 0 violations. `kicad-cli pcb drc --schematic-parity` against the board: 0 parity issues (every pad net matches the schematic, footprints match the symbols' Footprint fields, mounting holes and test points are excluded from the BOM on both sides). Regenerate with `python3 -I sch/make_schematics.py panel`; the `erc.json` beside it is the last report.

- `panel_bom.csv`: the per-board BOM, generated by `bom/make_bom.py` from the same netlist table, one line per orderable part with the manufacturer or style and the LCSC search term. The combined purchasing list for the whole system (2 × PDB + 1 × panel, spares, and the off-board hardware from Section 3A) is `bom/bom.md`, from the same script.

Reference names such as `J_24V_EXT, J_CAN1_INT, R_GND3` carry no trailing number, so KiCad's annotation tool reports them as unannotated when the netlist is exported. The names are deliberate and used throughout this document and the scripts; ERC, DRC and parity are unaffected. Do not run "Annotate schematic" with the reset option, or the references will be renumbered and stop matching the board.

The board has no copper pours: the only grounds are the 24V return and the three CAN grounds, which must stay separate except for the single R_GND3 bond, so every net is a discrete track. The CAN tracks run straight from the terminal block to the header because the two footprints put L, H and GND in the same left-to-right order once the header is flipped to the bottom. The generator checks that order from the pad positions and switches to a layer-crossing route if a different footprint ever mirrors it.

The layout script `panel_layout.py` below draws the 94 × 40 outline, places the four terminal blocks on the top side, flips the four right-angle headers and R_GND3 to the bottom, then sets each bottom header from its own pads and courtyard so that the pins are centred on the column and the wire exit faces the lower edge (a flipped footprint rotates the other way, and the XH footprint is anchored on pin 1). It adds the mounting holes from the board or the library, groups everything for safe re-runs, and refuses to place anything if its collision check fails. Its footprint envelopes are the measured KiCad courtyards and pads. Running the file with plain `python3` outside KiCad executes only the collision check and prints the wall cutout table.

```python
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
```
