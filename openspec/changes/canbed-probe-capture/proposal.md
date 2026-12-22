# Proposal

## Why

The only bus captures so far come from a Windows bus-analyser that is not always at the bench, and the question that matters most right now is how the IMU behaves against the motor commands. Two Longan CANBed RP2040 boards, one on each bus, flashed with a small probe firmware and read by a host logger, give the same nine-column CSV files the converter already consumes, with firmware frame counters that make dropped frames visible and microsecond timestamps instead of the analyser's milliseconds. This change is capture only: it ends at the CSV files. Merging and the MCAP output stay in the Python converter.

## What Changes

- **New probe firmware `tools/canbed_probe/`** for the CANBed RP2040 (MCP2515, one channel): listen-only at 1 Mbit/s, receive-buffer rollover on, every received frame stamped with the RP2040 microsecond clock and a running counter, streamed over USB CDC as fixed-size binary records; overflow bits of the controller read and reported in status records; a text handshake that reports firmware version, bus label and bitrate. Bus label (`motor` or `imu`) is a compile-time setting, so a board is flashed for one bus.
- **New host logger `canbed_log`** in `tools/can_analysis/`, Python with `pyserial`: opens one serial port per board, identifies each board by its handshake, pairs the host wall clock with each board's microsecond counter on its first frame, and writes one CSV per bus in the analyser's column order with time of day to the microsecond (`HH:MM:SS.mmmuuu`). A sidecar summary per bus records frames, counter gaps, controller overflows, start and stop times, and the host-to-board clock offset. `Ctrl-C` ends the session cleanly.
- **Replay harness**: the logger can read a recorded binary stream from a file instead of a port, so the CSV writer is tested on this VM without boards, and a fixture stream is committed.
- **Build and flash instructions** with `arduino-cli`, the Longan RP2040 board package and an MCP2515 library that exposes listen-only mode, in the tool's README, including the two facts to confirm on the first board (crystal frequency, interrupt pin) and the termination switch rule.
- **Not changed**: the converter `can_mcap`. Its reader already accepts the files at millisecond precision; keeping the extra digits is a separate change.

## Capabilities

### New Capabilities
- `canbed-probe-capture`: passive capture of the robot's CAN buses with CANBed RP2040 probes into analyser-format CSV files, with per-frame counters and microsecond time of day, two buses in one session on one host clock.

### Modified Capabilities
<!-- none: can-capture-to-mcap is unchanged; a separate change keeps the microsecond digits -->

## Impact

- **Code added**: `tools/canbed_probe/` (Arduino sketch, record format header, build notes), `tools/can_analysis/can_mcap/canbed_log.py` and `canbed_record.py` (host logger and record codec), `tools/can_analysis/fixtures/canbed_imu.bin`, tests in `tools/can_analysis/test_canbed_log.py`, README sections.
- **Dependencies**: `pyserial` added to `tools/can_analysis/requirements.txt`; on the build machine `arduino-cli`, the Longan RP2040 board package and the MCP2515 library. Flashing is drag-and-drop of the UF2 in BOOTSEL mode, no extra tool.
- **Hardware**: two CANBed RP2040 boards, CAN_H and CAN_L tapped on each bus, termination switch off on a terminated bus. The probe is listen-only and never acknowledges or transmits.
- **Where it runs**: the logger runs where the boards are plugged in, the Windows PC or this VM once USB passthrough is enabled; the CSVs go to the converter on Linux either way.
- **Not in this change**: MCAP output, the converter's microsecond reader, CAN FD, a live view, an enclosure or wiring harness.
- **Motor bus**: since 2026-12-22 the motors run on one CAN FD bus (`can0`, change `one-tick-leg-control-canfd`). The MCP2515 cannot decode FD frames, so a probe on `can0` captures nothing; the probe's place is `can1`, the IMU bus, and the motor bus stays with the Windows analyser.
