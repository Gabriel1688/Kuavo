# PDB Design Document, revision 10 (112 × 67 mm, two-sided THT plus six SMT GH CAN headers, 5 channels, bus-live bleed LED, KiCad project built)

Revision 10 is a footprint audit against the chosen parts: the only change on this board is the test-point pad, now the 1.0 mm-hole TestPoint_THTPad_D2.0mm_Drill1.0mm so a 0.64 mm square header pin fits (the 0.7 mm hole was for a wire loop). Revision 9 sizes each CAN port to its mate: the five motor ports are 2-pin JST GH (SM02B-GHS-TB, pin 1 CAN_H, 2 CAN_L, the order of the DM motor's own GH socket, H on the left), and the gateway port is 3-pin (SM03B-GHS-TB, pin 1 CAN_H, 2 CAN_L, 3 CAN_GND). Motor leads are therefore straight 2-pin GH leads at both ends, available pre-crimped, and a motor lead cannot physically be plugged into the gateway port. Revision 8 had moved the ports to the JST GH side-entry SMT family with the mating face at the board edge and the three CAN buses inboard of the pin row.

Sections 2, 3B and 4 below replace those sections of the existing document. Section 0 lists the line changes needed in Section 1 and Section 3A, and Section 5 is the cross-check against the bulkhead panel document with the open items.

## 0. Amendments to Section 1 and Section 3A of the existing document

Section 1, System Requirements:

- "each board driving 5 active motors + 1 spare output channel (6 channels per board) and providing 7 CAN bus ports" becomes "each board driving 5 motors (5 output channels per board) and providing 6 CAN bus ports (5 motors + 1 gateway port)".
- Add: "48V enters the chassis as one 8AWG pair through a KSS SB16 snap bushing beside the bulkhead panel (see the panel document). The junction outside is the capacitor bank's screw terminals: 8AWG from the 60A fuse, 16AWG to the brake module, 8AWG inside. Inside, the pair lands on PDB1 and a short 8AWG pair daisy-chains PDB1 to PDB2."
- Add: "The R4850G2 is set to 48.0 V and a 50 A current limit over its own CAN interface. This CAN link is outside the chassis and does not pass through the panel. Store the voltage setting with the non-volatile command so the supply does not come up at its 53.5 V default, which exceeds the motors' 52 V limit."

Section 3A, Power Supply Side Components (shared system hardware):

| Category | Component | Part | Qty | Change |
|---|---|---|---|---|
| Main Protection | 60A slow-blow MIDI fuse | Littelfuse 142.5631.5602 | 2 to 3 | was 80A 142.5631.5802 |
| Main Protection | M5 MIDI fuse holder | Littelfuse 04980900ZXT | 1 | unchanged |
| Energy Bleed | ZeroErr ePower-Board power dump module (电源泄放模块) | already owned, Taobao item 921276660418; 75 × 80 × 22.5 mm; input < 50 VDC; brake on 51 V, off 50 V; cage-clamp terminals, Ø1.9 mm wire hole; pins 1 DC+, 2 PE, 3 DC−, 4 BR, 5 B+ | 1 | Shunt device: DC+ / DC− to the capacitor bank's screw terminals on 16AWG (1.5 mm²), PE to the chassis. Thresholds fixed, not adjustable |
| Energy Bleed | Brake resistor for the module | 5Ω, 300 W, aluminium-housed, bolted to a metal surface; vendor's figure for a 3000 W 48 V system (the supplied 50 W part is for ≤400 W systems) | 1 (already owned) | Across BR and B+, 16AWG, short leads. Dumps 520 W while the module is on (51 V / 5Ω = 10.2 A) |
| Energy Bleed | Bus capacitor bank, 22 000 µF 63 V screw-terminal can | KEMET ALS81A223DF063, LCSC C6858372 (Ø36 × 105 mm, 105 °C, 14.7 A ripple, 22 mΩ); bleeder 2 × 1 kΩ 5 W CCO CR-L5W C334294 in series | 1 + 2 | The outside 48V junction: three lugs per terminal (6AWG trunk, 8AWG branch, 16AWG to the module DC+ / DC−), mounted beside the brake module outside the wall. Bleeder brings the bank below 10 V in about 70 s after power-off |
| Trunk cable | 8AWG silicone, red and black | with OT-10-5 lugs both ends (same lug as the branches) | fuse to the capacitor bank terminals | new row |
| Branch cables | 8AWG silicone, red and black | with OT-10-5 lugs both ends | 1 pair capacitor terminals → grommet → PDB1, 1 short pair PDB1 → PDB2 | new row |
| CAN gateways | EBYTE E810-DTU (CAN to Ethernet) | one per bus | 3 | new row: CAN1 (PDB1), CAN2 (PDB2), CAN3 (IMU) |
| CAN termination | 120Ω 1/4W resistors | across CANH and CANL | 6 | new row: one in each E810 terminal, one at the far end of each bus |

## 2. Design Architecture & Key Engineering Decisions

- **Through-hole, assembled on both sides, except the six CAN headers.** Every part is hand-solderable. The CAN headers are JST GH 1.25 mm side-entry SMT parts (2-pin SM02B-GHS-TB on the motor ports, 3-pin SM03B-GHS-TB on the gateway port), chosen over a THT clone because GH has no through-hole version and the GH latch is wanted at the board end; the pins and two anchor pads take a fine tip and flux. Two of the five fuses and two of the five XT30 outputs are mounted on the back of the board; everything else is on the front. Each side is soldered from the opposite face with a normal iron.
- **Board size and mounting.** 112 × 67 mm, 2-layer, 1 oz copper, four M3 mounting holes (ring-pad footprints, not connected to any net). Because the back carries fuses and connectors, the board mounts on standoffs of at least 12 mm and the back must remain reachable for fuse replacement. Insert the fuses last, after all soldering is done.
- **Power-side protection and regenerative braking.**
  - A 60A MIDI main fuse sits at the output of the Huawei R4850G2. The external brake / voltage-clamp module (threshold 51V) is wired downstream of that fuse: its lugs stack on the capacitor bank's screw terminals together with the trunk and branch cable lugs, so it sits on the motor side of the fuse and stays connected to the motor bus even if the main fuse opens.
  - The R4850G2 is set over CAN to 48.0 VDC output and a 50A output current limit. The fuse then runs at no more than 85% of rating and handles short circuits; the supply's current limit handles overload. The 48.0V setting keeps the ±5% dynamic overshoot below the 51V brake threshold.
- **Bus capacitance.** Each board carries two 1000uF 63V low-ESR electrolytics (C1, C2) across +48V and GND to absorb torque-step current transients from five QDD motors at the end of a long cable. No pre-charge circuit is fitted: the boards are bolted to the bus, never hot-plugged, and the R4850G2 soft-starts over 3 to 8 s. A single bus-live LED (LED1) with a 15kΩ 1/2W resistor (R1) across +48V and GND bleeds the bank from 48V to under 10V in about 50 s after power-off and shows that the bus is charged.
- **5-channel power distribution (per board).**
  - Each channel has a 6.35×32 mm 15A slow-blow ceramic fuse (EATON BK/MDA-15-R, MDA datasheet: 250 Vac / 125 Vdc, 10 kA DC interrupting, holds 100%, opens at 135% within 60 min and 200% within 120 s) in Littelfuse 122-series PCB clips (122 088, beryllium copper, 30 A max; the 102 series is only rated 15 A and is not used), matched to the 15A continuous rating of the XT30PW-M output connector, so the fuse protects the connector, the wiring and the motor input in that order.
  - A 1.5KE56CA bidirectional TVS across each output clamps sub-microsecond spikes from hot-plugging, fuse opening into cable inductance, and cable ringing. It does not hold the bus under the motor's 52V limit; only the brake module and the bus capacitors do that.
  - Channels 1 to 5 drive the five motors. There is no spare channel; the second PDB covers the other five motors.
- **Bus-live LED, no per-channel LEDs.** The per-channel fuse-status LEDs were dropped to shorten the board. One 5 mm water-clear ultra-bright green LED (LED1, MEIHUA MHL5013UGTC) next to the input lugs is fed from +48V through R1 (VO MF1/2WS 15kΩ 1/2W 1%, about 3.1 mA, 0.14 W); an InGaN LED is clearly visible at that current. It warns that the capacitor bank is charged and bleeds it after power-off. A blown branch fuse is found by measuring from TP_IN to the XT30 positive pin of that channel.
- **6-port CAN hub and grounding (per board).**
  - Six JST GH 1.25 mm side-entry SMT headers along the right edge with the mating face at the edge, all paralleled on the PCB: five 2-pin SM02B-GHS-TB (J6 = CAN #1 to J10 = CAN #5) to the motors with CAN_H and CAN_L only, and one 3-pin SM03B-GHS-TB (J11 = CAN #6) through the bulkhead panel (CAN1 for PDB1, CAN2 for PDB2) to the E810 gateway, also carrying CAN_GND. Pin order: motor ports 1 CAN_H, 2 CAN_L (the DM motor socket is H, L); gateway port 1 CAN_H, 2 CAN_L, 3 GND (CAN_GND net).
  - No termination resistors on the board. The bus is terminated at exactly two points off-board: the farthest motor, using the DM motor's own terminator option enabled on that one motor only and disabled on the other four, and the E810 gateway. The E810-DTU has no built-in terminator, so the gateway-end 120Ω is a discrete 1/4W resistor fitted across CANH and CANL in the E810's screw terminal.
  - CAN_GND joins power GND at a single point through a 0Ω resistor (R_GND).
- **Test points.** Two 2.54 mm single pins on the front, both at the left end: TP_IN (+48V) and TP_GND1 (power GND).
- **Floor plan.**
  - Left: +48V and GND M5 lugs, C1, C2, TP_IN, TP_GND1, and the bus-live LED1 with R1 between the lugs. A +48V copper strip runs along the top edge on both layers; GND fills the rest of both layers. Mounting hole H3 sits mid-way up the left edge between the two lugs.
  - Middle: five channels at 13.6 mm pitch, fuses vertical in Littelfuse 122 clips. Per the 102/122 datasheet each clip has two Ø1.98 mm legs 7.62 mm apart in line with the fuse, and the outer holes of the pair are 34.21 mm apart ("A" = 1.347 in for a 1-1/4 in fuse), so the clip centres are 26.59 mm apart. Legs at y = 12.4 / 20.0 (+48V, inside the strip) and 39.0 / 46.6 (output). Odd channels (1, 3, 5) have fuse and XT30 on the front, even channels (2, 4) on the back. Each TVS is on the face opposite its fuse, 6 mm left of the column centre so its pads clear the inner clip legs. Clips are 10.67 mm tall, which the 12 mm rear standoffs allow for.
  - Right: R_GND (vertical, just inboard of the header column), then the six CAN headers on the right edge. Mounting hole H2 sits above channel 5 in the +48V strip, H4 in the bottom-right corner below the header column.
  - Copper and branch routing: 1 oz copper (2 oz was the first choice and was dropped on cost). Each branch therefore runs on both layers, joined through the through-hole pads at its ends: a 6 mm wide track from the TVS branch pad down the column centre over both pins of the output clip, then 4 mm to XT30 pin 1. By IPC-2221 (external, 20 °C rise) that is about 24 A on the 6 mm run and 18 A on the 4 mm run, against the 15 A fuse. The +48V strip is 19 mm wide on both layers, about 54 A at 20 °C rise, and the first section near the input lug sees at most the 50 A supply limit, about 16 °C rise. Pours keep a 1 mm copper gap from every other net (changed from KiCad's 0.5 mm default on 2026-12-11), above the IPC-2221 bare-copper 0.6 mm for up to 100 V, so the 48 V to GND spacing does not rely on the solder mask; pads connect to the pours solid, with no thermal-relief spokes. The CAN hub is three vertical buses: CAN_GND inboard of the pin row on the front, CAN_H under the header bodies on the back, CAN_L under the bodies on the front, so no stub crosses another bus on its own layer. R1 to LED1 is a short front-side track; everything else connects through the +48V and GND pours.

## 3B. KiCad Dual-Layer PCB Components (Per Board: 112 mm × 67 mm, 1 oz Copper, THT both sides)

| Category | Component | Part No. / Specification | Search Term | Qty / Board | Notes and KiCad Footprint |
|---|---|---|---|---|---|
| Board Input | M5 ring terminals and posts | OT-10-5 lug (8AWG cable), AOFENG M5 × 16 304 bolt with captive spring + flat washer (C5341527) from the top, AOFENG DIN6923 M5 304 flange nut (C5138823) under the board | C5341527 + C5138823 | 2 sets (PDB1 carries two lugs per pad: in from the capacitor bank, out to PDB2) | 1× +48V, 1× GND (MountingHole_5.3mm_M5_Pad), front |
| Bus Caps | Electrolytic capacitor | 1000uF 63V, Ø16×25 mm, 7.5 mm pitch, 105°C low-impedance long-life | NCC EKYA630ELL102ML25S (KYA series), LCSC C515859 | 2 | C1, C2, front (CP_Radial_D16.0mm_P7.50mm) |
| Branch Fuses | 15A time-delay ceramic fuse | EATON BK/MDA-15-R | C3157163 | 7 | 6.35×32 mm, 250 Vac / 125 Vdc, 10 kA DC interrupting; 5 active + 2 spares |
| Fuse Clips | Littelfuse 122-series PCB fuse clip, straight leads, ear end-stop | Littelfuse 0122 0088Z (122 088), BeCu tin-plated, 30 A max | C206903 | 10 | 2 per fuse. Footprint from the 102/122 datasheet: two Ø1.98 holes per clip on 7.62 mm in line with the fuse, outer holes 34.21 mm apart; board uses Ø2.0 drills with Ø4.0 pads. Do not substitute the 102 series (15 A max). |
| Branch Outputs | Horizontal board-mount XT30 | AMASS XT30PW-M30.G.Y (3 mm pins, yellow) | C431092 | 5 | J1, J3, J5 front; J2, J4 back; all on the bottom edge, housing overhangs the edge. KiCad footprint Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal |
| Transient Clamp | Bidirectional TVS | Littelfuse 1.5KE56CA, DO-201AD THT | C1973354 | 5 | D1 to D5, each on the face opposite its fuse (D_DO-201AD_P15.24mm_Horizontal, mounted vertical) |
| CAN Connectors, motors | JST GH 1.25 mm 2-pin side-entry SMT header | JST SM02B-GHS-TB(LF)(SN), 1 A, latching, genuine part from Taobao; pin 1 CAN_H, 2 CAN_L. Motor leads: GHR-02V-S at both ends with SSHL-002T-P0.2 terminals, or pre-crimped GH1.25 2P leads | Taobao | 5 | J6 (#1) to J10 (#5), right edge, front, mating face at the edge. KiCad library footprint Connector_JST:JST_GH_SM02B-GHS-TB_1x02-1MP_P1.25mm_Horizontal (0.6 × 1.7 pin pads, 1 × 2.7 anchor pads) |
| CAN Connector, gateway | JST GH 1.25 mm 3-pin side-entry SMT header | JST SM03B-GHS-TB(LF)(SN), 1 A, latching, genuine part from Taobao; pin 1 CAN_H, 2 CAN_L, 3 CAN_GND. Lead to the panel: GHR-03V-S at both ends, or a pre-crimped GH1.25 3P lead | Taobao | 1 | J11 (#6), right edge, front, below the motor ports. KiCad library footprint Connector_JST:JST_GH_SM03B-GHS-TB_1x03-1MP_P1.25mm_Horizontal |
| Bus-Live LED | 5 mm water-clear ultra-bright green LED | MEIHUA MHL5013UGTC, InGaN pure green, water-clear lens | C7470870 | 1 | LED1, front, beside the input lugs (LED_D5.0mm, 2.54 mm pitch) |
| Bleed Resistor | 15kΩ 1/2W 1% metal film axial | VO (翔胜) MF1/2WS-15K±1%-OT52, D2.7 × L6.2 mm | C601870 | 1 | R1, vertical mount, front, +48V to LED1 anode (R_Axial_DIN0207_L6.3mm_D2.5mm_P2.54mm_Vertical) |
| Star Ground | 0Ω jumper resistor | 1/4W 0Ω axial or wire link | 0R 1/4W Axial Resistor | 1 | R_GND, vertical mount, front |
| Test Points | 2.54 mm single pin | Standard breakaway header, 0.64 mm square pin | 2.54mm Pin Header | 2 pins | TP_IN, TP_GND1, front, left end (TestPoint_THTPad_D2.0mm_Drill1.0mm) |
| Mounting | M3 standoffs and screws | M3 × 12 mm (or taller) standoffs, M3 × 6 screws | M3 12mm standoff | 4 standoffs, 8 screws | H1 to H4 (MountingHole_3.2mm_M3_Pad, no net); back must stay accessible |

Removed from the previous revision: the five per-channel status LEDs and their 22kΩ resistors (replaced by the single bus-live LED1 / R1), the right-hand test points TP_GND2 and TP_CAN_GND, the spare sixth channel, the seventh CAN port, the 120Ω CAN termination resistors (now fitted at the farthest motor and the gateway, off-board) and the "spare, unpopulated" capacitor rows (C1 and C2 are now populated).

Also change in Section 3A: main fuse becomes Littelfuse 142.5631.5602 (60A, 58VDC), same M5 holder, 2 to 3 pieces; brake module threshold 51V.

## 4. KiCad project and layout script

The board exists as a KiCad 10 project in `kicad/pdb/`, built and verified with the Flatpak KiCad on the development machine (`kicad-python` and `kicad-cli` wrappers in ~/.local/bin):

- `pdb.kicad_pro`, `pdb.kicad_pcb`: the project and the finished board (34 footprints, all nets connected, DRC: 0 errors, 0 unconnected items, 10 warnings that are the XT30 silkscreen outlines crossing the board edge where the plugs overhang by design). Pad 4 of each CAN header carries the `unconnected-(…)` net name KiCad gives a no-connect pin, so the parity check is clean.
- `pdb.pretty/`: the one project footprint: the Littelfuse 102/122 clip pair re-centred on the fuse (`Fuseholder_Clip-6.3x32mm_Littelfuse_102_122_Pair_P26.59mm`, derived from the KiCad library's inline footprint, 4 mm pads). The CAN header comes from the KiCad library (Connector_JST). `fp-lib-table` registers them as library `pdb`.
- `make_board.py`: builds the board from scratch. It holds the netlist as a table (reference → library footprint, value, pad → net), loads the footprints, runs `pdb_layout.py` for placement, sides, pours and stitching vias, then adds the branch, CAN and LED tracks, tidies the silkscreen labels and saves. Re-run it after any change to the layout script:

```bash
cd hardware/kicad/pdb && kicad-python make_board.py && kicad-cli pcb drc --severity-all --exit-code-violations -o drc.json --format json pdb.kicad_pcb
```

- `drc.json`, `render_top.png`, `render_bottom.png`: the last DRC report (now run with the schematic-parity check) and 3D renders of both sides (`kicad-cli pcb render`).
- `../mechanical/mechanical.md`, `../mechanical/mechanical_pdb.svg`, `../mechanical/mechanical_panel.svg`, `../mechanical/mechanical.pdf`: the mechanical document (support holes, lug holes, connector edges, heights, wall machining), drawings generated by `../mechanical/mechanical_svg.py` from `../pcb/*_layout.py`.
- `pdb.kicad_sch`, `pdb_schematic.pdf`: the schematic, generated by `sch/make_schematics.py` from the same netlist table that builds the board, with the library symbols embedded so it opens without library setup. It is a netlist schematic: one sheet, every pin on a short stub with a global net label, and the design notes as text. ERC: 0 violations. `kicad-cli pcb drc --schematic-parity` against the board: 0 parity issues (every pad net matches the schematic, footprints match the symbols' Footprint fields, mounting holes and test points are excluded from the BOM on both sides). Regenerate with `python3 -I sch/make_schematics.py pdb`; the `erc.json` beside it is the last report.

- `pdb_bom.csv`: the per-board BOM, generated by `bom/make_bom.py` from the same netlist table, one line per orderable part with the manufacturer or style and the LCSC search term. The combined purchasing list for the whole system (2 × PDB + 1 × panel, spares, and the off-board hardware from Section 3A) is `bom/bom.md`, from the same script.

Reference names such as `J_IN_POS, TP_IN, R_GND` carry no trailing number, so KiCad's annotation tool reports them as unannotated when the netlist is exported. The names are deliberate and used throughout this document and the scripts; ERC, DRC and parity are unaffected. Do not run "Annotate schematic" with the reset option, or the references will be renumbered and stop matching the board.

The layout script `pdb_layout.py` below places every footprint on the correct side, draws the outline, creates and fills the +48V and GND zones on both layers, drops stitching vias only where no pad of another net is nearby, and groups everything it made so a re-run replaces the previous result. Its footprint envelopes are the measured KiCad courtyards and pads. It orients fuses, TVS and capacitors from the netlist, re-centres the DO-201 TVS on its pads (that footprint is anchored on pad 1) and sets each XT30PW-M from its pads so that the pin pair is centred on the column and the pegs face the edge on either side of the board. It runs a geometry collision check first and refuses to place anything if the check fails. Running the file with plain `python3` outside KiCad executes only the check; inside the PCB editor use Tools → Scripting Console → `exec(open(r"<path>/pdb_layout.py").read())` on a board that already holds the footprints and nets.

```python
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
```

## 5. Cross-check with the bulkhead panel document, and open items

Agreed between the two documents:

- 48V path: PSU → 60A MIDI fuse → 8AWG with OT-10-5 → capacitor bank screw terminals (with the brake module lugs) → 8AWG with OT-10-5 through the wall grommet → PDB1's M5 lugs → short 8AWG pair → PDB2's M5 lugs. Same lug sizes at both ends of each cable; PDB1 carries two lugs per pad.
- CAN: PDB motor ports are 2-pin JST GH SM02B-GHS-TB with pin 1 CAN_H, 2 CAN_L, matching the DM motor socket, so motor leads are straight GHR-02V-S leads. PDB port 6 and the three panel headers are 3-pin SM03B-GHS-TB with pin 1 CAN_H, 2 CAN_L, 3 GND, and the panel's terminal blocks use the same order, so PDB-to-panel leads are straight GHR-03V-S leads. PDB port 6 → panel CAN1 (PDB1) or CAN2 (PDB2) → E810-DTU.
- Grounding: each PDB bus is bonded to power GND once, through R_GND on the PDB; the E810's GNDA is isolated. CAN3 (IMU) is bonded once through R_GND3 on the panel. No PDB bus touches the IMU ground.
- Termination: no resistors on any board. Each bus has one 120Ω in its E810 terminal and one at the far end.

Resolved:

1. Far-end 120Ω on CAN1 and CAN2: the DM motor's terminator option, enabled on the farthest motor of each bus only.
2. LPMS-IG1 has no internal terminator: a 120Ω 1/4W goes across CAN+ and CAN- in its M12 breakout (panel document, Section 1.1).
3. E810-DTU GNDA is isolated from GND: the panel CAN3 GND pin connects to GNDA as drawn.
4. R4850G2 control CAN runs outside the chassis, and 48.0 V / 50 A are stored non-volatile. Confirmed and already set.
6. Brake module: ZeroErr ePower-Board, fixed thresholds 51 V on / 50 V off, input < 50 VDC, cage-clamp terminals that accept 16AWG, external resistor on BR / B+. Cable to the capacitor bank terminals is 16AWG, bare end under the terminal washer (no lug); PE to the chassis.
8. Covered by item 4: the supply never comes up above the dump module's 50 VDC input limit.
5. Fuse-clip footprint and XT30PW-M direction. The first footprint (clips 34 mm apart, two legs across the fuse on 5.08 mm, Ø1.6 holes) was wrong and would not have held a 31.75 mm fuse. Corrected in revision 7 against the uploaded Littelfuse 102/122 datasheet and the EATON MDA datasheet: legs in line with the fuse on 7.62 mm, clip centres 26.59 mm, Ø2.0 holes. Board rebuilt, DRC and parity clean, Gerbers regenerated. The XT30 check had forced the channel pitch from 10 to 13.6 mm and the board to 112 × 67 mm (Section 2, floor plan).
7. External capacitor bank: decided at 22 000 µF 63 V, one KEMET ALS81A223DF063 screw-terminal can (C6858372) across DC+ / DC− at the brake module, with two 1 kΩ 5 W cement resistors in series as bleeder (C334294). At 1 kW of excess regeneration the bus rises 1 V in about 1.1 ms instead of 200 µs with the PDB capacitors alone, which gives the 51 V chopper time to act. The vendor's 96 000 µF figure was considered and not adopted.

Still open before fabrication: none. Every footprint on this board was checked against its part's drawing in revision 10: Littelfuse 122 clip (1.98 mm holes, 7.62 in-line legs, 26.59 mm pair spacing), DO-201AD TVS (1.6 mm holes for 1.3 mm leads), KYA 16 × 25 capacitor (7.5 mm pitch, 0.8 mm leads in 1.2 mm holes), 5 mm LED and axial resistors on standard pitches, AMASS XT30PW-M and JST GH on the KiCad library footprints for the genuine parts, and the test points corrected to 1.0 mm holes.

