# canbed_probe: CANBed RP2040 as a passive CAN probe

Firmware for a Longan CANBed RP2040 (MCP2515, one channel) that listens on
one of the robot's CAN buses and streams every frame over USB with a
microsecond stamp and a running counter. The host side is
`tools/can_analysis/can_mcap/canbed_log.py`, which writes the bus-analyser
CSV that `python -m can_mcap` converts to MCAP. Two boards, one per bus,
are logged in one session.

The probe runs the controller in listen-only mode: it never acknowledges,
transmits or sends error frames, so the robot and the IMU do not see it.

## Toolchain (done once, no root needed)

```bash
# arduino-cli into ~/.local/bin
curl -fsSL https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_64bit.tar.gz | tar xz -C /tmp arduino-cli
install -m 755 /tmp/arduino-cli ~/.local/bin/arduino-cli
# Longan's RP2040 board package (an arduino-pico derivative: setup1/loop1 available)
arduino-cli config init --additional-urls https://raw.githubusercontent.com/Longan-Labs/Longan-RP2040/main/package_rp2040_index.json
arduino-cli core update-index
arduino-cli core install longan-rp2040:longan-rp2040      # 1.0.3 at the time of writing
# MCP2515 library with listen-only mode and a crystal parameter
arduino-cli lib install mcp_can                            # coryjfowler, 1.5.1
```

Board FQBN: `longan-rp2040:longan-rp2040:canbed2040` (board name "CANBed 2040").
It uses the Pico variant, so Arduino pin N is GPIO N; the MCP2515 chip select
is pin 9 = GP9.

## Build, one UF2 per bus

```bash
cd tools/canbed_probe
arduino-cli compile --fqbn longan-rp2040:longan-rp2040:canbed2040 \
  --build-property compiler.cpp.extra_flags=-DPROBE_BUS=imu   --output-dir build/imu   .
arduino-cli compile --fqbn longan-rp2040:longan-rp2040:canbed2040 \
  --build-property compiler.cpp.extra_flags=-DPROBE_BUS=motor --output-dir build/motor .
```

Other build-time settings (`-D...` in the same `extra_flags`, space separated):

| Define | Default | Meaning |
|---|---|---|
| `PROBE_BUS` | `imu` | bus label reported in the handshake, `motor` or `imu` |
| `PROBE_CS_PIN` | `9` | MCP2515 chip select |
| `PROBE_INT_PIN` | `-1` | MCP2515 INT GPIO; `-1` polls CANINTF over SPI instead |
| `PROBE_CRYSTAL_HZ` | `16000000` | MCP2515 crystal; `8000000` if 1 Mbit/s frames do not arrive |

## Flash

Hold BOOTSEL while plugging the board in; it appears as a USB drive named
`RPI-RP2`. Copy `build/<bus>/canbed_probe.ino.uf2` onto it. The board
reboots as a USB serial device (`/dev/ttyACM*` on Linux, `COM*` on Windows).

Check it: open the port at any baud rate, send `?`, expect
`CANBED-PROBE 1 bus=imu bitrate=1000000 crystal=16000000 fw=0.1.0`.

## Wiring

- CAN_H and CAN_L to the bus (screw terminal, or DB9 which is OBD-II pinout
  by default). Ground to the robot's CAN ground.
- 120 ohm termination switch OFF on the robot's buses, which are terminated
  at both ends already. ON only on an unterminated bench stub.

## First-board checks (record the outcome here)

Two facts are not in Longan's documentation and must be confirmed on the
first board:

1. Crystal. Build with the default 16 MHz, attach to a bus with known
   traffic (the IMU alone at 250 Hz is enough), run the logger. If frames
   arrive with the expected ids and no CRC failures, 16 MHz is right. If
   nothing arrives, rebuild with `-DPROBE_CRYSTAL_HZ=8000000`.
   Outcome: _pending, boards on order_.
2. Interrupt pin. Polling makes it optional. If the silkscreen or schematic
   names the MCP2515 INT GPIO, set `PROBE_INT_PIN` to it and the receive
   loop waits on the pin instead of polling.
   Outcome: _pending_.

Also confirm in listen-only mode that `rx_err_count_last` and
`tx_err_count_last` in the sidecar summary stay 0 and that the robot's
`[can]` and `[imu]` counters are unchanged with the probe attached.

## Protocol

See `record.h`: 24-byte binary records with sync byte and CRC-8, frame and
status types, and the `?` / `S` / `X` text commands. The Python twin is
`tools/can_analysis/can_mcap/canbed_record.py`; `test_canbed_log.py` checks
the two agree on a known record.

## Design notes

- Core 1 drains the controller (poll `CANINTF`, read both receive buffers,
  rollover enabled by the library) into a 256-record lock-free queue; core 0
  writes the queue to USB in 384-byte bursts and answers commands. A full
  queue increments `host_drop`, reported in the status record.
- `EFLG` is read once a second with a direct SPI READ, overflow bits are
  cleared with BIT MODIFY (the library has no public call for this), and
  the count goes into the status record.
- USB CDC ignores the baud rate; at 2 750 frames/s the stream is 66 kB/s.

## Which bus the probe can see

The MCP2515 is a classic CAN controller. Since 2026-12-22 the motors share one
CAN FD bus (`can0`, 5 Mbit/s data phase, change `one-tick-leg-control-canfd`);
the probe cannot decode those frames and, in listen-only mode, stays silent on
that bus, so a capture there is empty. Use the probe on `can1`, the IMU bus,
which stays classic 1 Mbit/s. The motor bus keeps the Windows analyser.
