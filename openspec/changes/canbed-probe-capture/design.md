# Design

## Context

See proposal.md, Why. Facts established before this design, from the board documentation and the Longan library source read on 2026-12-21, and from this repo:

- CANBed RP2040: MCP2515 on SPI with chip select at Arduino pin index 9, 120 ohm termination switch on board, DB9 in OBD-II pinout by default, CAN 2.0B up to 1 Mbit/s. The documentation does not state the crystal frequency or the controller's interrupt pin; the Longan library hard-codes 16 MHz bit-timing tables, which is strong evidence for 16 MHz. Board package: Longan's own RP2040 package, board name "CANBed 2040".
- The Longan library (`mcp_canbus`) has no public listen-only mode, no interrupt support and no clock parameter; it does enable receive-buffer rollover (`BUKT`) by default and polls `checkReceive()` over SPI. The widely used `coryjfowler/MCP_CAN_lib` exposes `setMode(MCP_LISTENONLY)`, a crystal parameter in `begin()`, and the same register layout. Both talk to the same chip.
- Bus load from the vcan rehearsal, same frame mix as hardware: motor bus about 2 750 frames per second, IMU bus 750. A frame every 360 µs on the motor bus; the MCP2515 holds two frames.
- The converter (`tools/can_analysis/can_mcap`) reads the analyser CSV by column position, decodes GBK then utf-8, parses time of day with fractions of any length but truncates to milliseconds today, and spreads equal timestamps by serial number.
- Verified during implementation (2026-12-21): Longan's board package 1.0.3 is an arduino-pico derivative (`setup1`/`loop1` weak symbols in its `main.cpp`), its CANBed 2040 board uses the Pico variant so Arduino pin 9 is GP9, and `mcp_can` 1.5.1's `getError()` returns the raw `EFLG` register. `arduino-cli` now lives in `~/.local/bin` on this VM; the VM still sees no USB serial devices, so the live run happens where the boards are plugged in.

Diagram style: lightweight C4-inspired, ASCII. One container diagram; the firmware's two cores are the only internals worth drawing.

### Container diagram

```
  motor bus 1 Mbit/s              IMU bus 1 Mbit/s
     | tap CAN_H/CAN_L               | tap CAN_H/CAN_L
     v                               v
  +--------------------------+    +--------------------------+
  | CANBed RP2040  "motor"   |    | CANBed RP2040  "imu"     |
  |  MCP2515 listen-only     |    |  (same firmware,         |
  |  core 1: poll CANINTF /  |    |   BUS_LABEL=imu)         |
  |   INT, read RXB0/1, stamp|    |                          |
  |   micros, seq++, queue   |    |                          |
  |  core 0: queue -> USB CDC|    |                          |
  |   24-byte records        |    |                          |
  +------------+-------------+    +------------+-------------+
               | USB CDC                        | USB CDC
               v                                v
  +--------------------------------------------------------------+
  | host logger  canbed_log  (Python, pyserial)                  |
  |  handshake "?" -> "CANBED-PROBE 1 bus=motor bitrate=1000000" |
  |  wall clock at first frame <-> board micros (per board)      |
  |  record -> CSV row, analyser columns, HH:MM:SS.mmmuuu        |
  |  gaps, overflows, offsets -> sidecar summary                 |
  +-----------------------+--------------------------------------+
                          | motor.csv, imu.csv, *.summary.json
                          v
            can_mcap --motor motor.csv --imu imu.csv   (existing, unchanged)
```

- Boundary: this change ends at the CSV and sidecar files. The converter is a consumer and is not modified.
- Responsibilities: firmware owns the bus and the timestamps; the logger owns wall time, identity, file format and loss accounting; the converter owns decoding and MCAP.
- Key relationship: both CSVs take their time of day from one host clock, which is what lets the converter merge them as "same session".
- Assumptions: 16 MHz crystal (verified on first flash by whether 1 Mbit/s frames are received cleanly), interrupt pin unknown and not required (polling, see D2). Dual-core support confirmed from the board package source.

## Goals / Non-Goals

**Goals:**
- Zero frame loss at full motor-bus load, and visible loss when it ever happens.
- Files the existing converter reads unchanged.
- Two boards, one session, one clock.
- Testable on this VM without boards through replay.

**Non-Goals:**
- Transmitting on the bus, CAN FD, live viewing, MCAP output, enclosure or cabling.
- Supporting the CANBed V1 (ATmega32U4); it cannot keep up on the motor bus.

## Decisions

**D1. Binary records over USB; the host formats the CSV.**
A 24-byte record per frame: sync byte, record type, flags and DLC, 32-bit counter, 32-bit microseconds, 32-bit CAN id, 8 data bytes, CRC-8. At 2 750 frames per second that is 66 kB/s, far below USB CDC on the RP2040, and the firmware never formats text. The host, with a real CPU and the wall clock, writes the quoted nine-column CSV. Status records (type 2) carry the overflow count, the controller error flags and a heartbeat every second so a silent board is noticed. Alternative: the reference sketch's text output; rejected because it spends the MCU's margin on `Serial.print` and has no counter, no overflow report and no sub-millisecond time.

**D2. Poll the controller from the second core; no dependence on the interrupt pin.**
Core 1 loops on reading `CANINTF` over SPI (about 3 µs at 10 MHz) and drains both receive buffers when set, stamping with `micros()` as it reads; frames go into a lock-free queue to core 0, which writes USB. If the interrupt pin is identified on the board, the loop waits on it instead of polling, which is a one-line change. If the board package does not offer `setup1()`/`loop1()`, the same loop runs single-core with the USB write non-blocking; the arithmetic still fits (about 20 µs per frame of SPI and 360 µs between frames). Rollover from RXB0 to RXB1 is enabled so one late read costs nothing.

**D3. MCP2515 library with listen-only mode.**
`coryjfowler/MCP_CAN_lib`: `begin(MCP_ANY, CAN_1000KBPS, MCP_16MHZ)` then `setMode(MCP_LISTENONLY)`. The Longan library is not used because listen-only is private there. If reception fails at 16 MHz on the first board, the crystal is 8 MHz and the one constant changes; the README records the outcome.

**D4. Bus label compiled in, reported in the handshake.**
`BUS_LABEL` is a build define (`motor` or `imu`); on `?` the firmware answers one text line with version, label, bitrate and crystal before switching to binary streaming on `S`. The logger maps ports to files by label, never by port order. Alternative: a label stored in flash and set over USB; rejected for now as more firmware for no bench benefit with two boards.

**D5. Time: wall clock paired to board microseconds at the first frame, per board.**
`t_wall = T0_host + (micros - micros_first)`, with 32-bit microsecond wrap unwrapped by the logger. Offset and the host's receive latency estimate (host receive time minus derived time at the first frame) go into the sidecar. Both boards pair against the same host clock, so the alignment error between buses is the USB latency difference, about a millisecond. The CSV writes the derived time as `HH:MM:SS.mmmuuu`.

**D6. CSV compatibility fields.**
serial = probe counter; frame type "data frame" or "remote frame" from the RTR flag; frame format "standard frame" or "extended frame" from the IDE flag; CAN type "CAN"; ID `0X%03X` (or `0X%08X` for extended); status "receive"; DLC; payload as lowercase hex pairs separated by spaces. Header row in English. File written as utf-8, which the converter's GBK-first decoder accepts since every field is ASCII.

**D7. Losses are visible in two places.**
Counter gaps stay in the CSV (there is no row for a frame the probe never saw), and the sidecar lists gap count, frames lost by gap arithmetic, controller overflows, CRC-failed records and resynchronisations. No pseudo-rows go into the CSV, so the converter's raw channel count stays equal to real frames.

**D8. Layout.**
`tools/canbed_probe/canbed_probe.ino`, `record.h` (shared record layout, also the reference for the Python codec), `README.md` with `arduino-cli` commands, board package URL, library, flashing by UF2 and the two first-board checks. `tools/can_analysis/can_mcap/canbed_record.py` (codec and CRC), `canbed_log.py` (ports, handshake, replay, CSV, sidecar), CLI `python -m can_mcap.canbed_log --port /dev/ttyACM0 --port /dev/ttyACM1 --out-dir captures/`, and `--replay FILE --bus imu` for the fixture.

## Risks / Trade-offs

- [Crystal is 8 MHz, not 16] → first-flash check in the README; one constant.
- [Longan board package lacks the second core API] → D2 single-core fallback, same loop; measured headroom recorded in the README.
- [USB CDC stalls when the host is slow to read] → firmware queue sized for 256 frames (about 90 ms on the motor bus); a full queue increments a "host drop" counter in the status record and is reported like an overflow.
- [Host clock pairing error] → the pairing is at the first frame, after the port is open and the handshake done, so it excludes enumeration time; the residual is USB latency, recorded in the sidecar and comparable to the analyser's 1 ms resolution.
- [Boards swapped between buses] → the label is in the handshake; the logger refuses to start if two boards report the same label.
- [Nothing testable here without hardware] → replay harness and fixture stream; the live run is the final task and is recorded with its sidecar.

## Migration Plan

New tool. Nothing to migrate; removing the two directories reverts it.

## Open Questions

- Interrupt pin of the MCP2515 on the CANBed RP2040: not in the documentation. Polling makes it optional; identified on the first board if the silkscreen or schematic shows it.
