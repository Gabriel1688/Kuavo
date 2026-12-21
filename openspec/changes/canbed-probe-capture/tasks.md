# Tasks

## 1. Record format and host codec

- [x] 1.1 Write `tools/canbed_probe/record.h` (24-byte record: sync 0xAA, type 1 frame / 2 status, flags+DLC, u32 counter, u32 micros, u32 id, 8 data bytes, CRC-8) and `tools/can_analysis/can_mcap/canbed_record.py` (encode, decode, resync on bad sync or CRC); verify a Python round trip of 1 000 random records and that one corrupted byte is detected and skipped with the next record found.

## 2. Host logger (spec: output is the analyser's CSV; two buses share the host clock; testable without hardware)

- [x] 2.1 Implement `canbed_log.py`: open each `--port`, send `?`, parse the handshake line (version, bus label, bitrate, crystal), refuse duplicate labels, send `S`, read records; `--replay FILE --bus LABEL` reads a recorded stream instead; verify with a fake serial object that two ports with labels in swapped order map to the right files.
- [x] 2.2 Implement time pairing and CSV writing: wall clock at the first frame per board, 32-bit microsecond unwrap, `HH:MM:SS.mmmuuu`, the nine quoted columns of design D6, header row, utf-8; verify a replayed stream produces the expected CSV and that the converter (`python -m can_mcap --imu file.csv`) reports zero skipped rows and a raw count equal to the rows.
- [x] 2.3 Implement the sidecar summary (`<bus>.summary.json`): frames, counter gaps and frames lost, controller overflows and host drops from status records, CRC failures and resyncs, start and stop wall time, clock offset per board; verify the fixture with a deliberate counter gap reports one gap of the right size.
- [x] 2.4 Add `pyserial` to `requirements.txt`, the CLI (`python -m can_mcap.canbed_log --port ... --out-dir ...`), `Ctrl-C` handling that flushes and closes both files, and README usage; verify `--help` and a clean stop in replay mode.
- [x] 2.5 Commit `fixtures/canbed_imu.bin` (a recorded or synthesised stream of IMU frames with one gap and one status record) and `fixtures/canbed_imu.expected.csv`; write `test_canbed_log.py` covering codec, resync, handshake mapping, time derivation, CSV columns, sidecar counts; verify `python -m unittest` passes.

## 3. Probe firmware (spec: invisible on the bus; every frame recorded)

- [x] 3.1 Set up the toolchain on the build machine: `arduino-cli`, the Longan RP2040 board package (board "CANBed 2040") and `coryjfowler/MCP_CAN_lib`; record the exact commands in `tools/canbed_probe/README.md`; verify an empty sketch compiles for the board.
- [x] 3.2 Write `canbed_probe.ino`: CS at pin index 9, `begin(MCP_ANY, CAN_1000KBPS, MCP_16MHZ)`, `setMode(MCP_LISTENONLY)`, rollover on; receive loop on core 1 (or single core per design D2) stamping `micros()` and a counter, queue to core 0, USB writes of the record; `EFLG` read on every drain and a status record every second with overflow and host-drop counts; `?` handshake with `BUS_LABEL`, `S` to start streaming; verify it compiles for both labels and the record layout matches `record.h`.
- [ ] 3.3 First-board check: flash one board, attach it to a bench bus with known traffic (the IMU alone is enough), confirm frames arrive at 1 Mbit/s (else switch to 8 MHz and record it), confirm the controller's error counters stay zero in listen-only mode, note the interrupt pin if identifiable; record the outcome in the README.

## 4. Session capture (spec scenarios: full motor-bus load; same event on both buses)

- [ ] 4.1 With both boards flashed (`motor`, `imu`) and attached, run the logger for 60 s during a bench run with the robot driving the motors and the IMU streaming; verify the sidecars report zero gaps and zero overflows on both buses, the converter merges the two CSVs into one time-ordered MCAP with no offset flag, and the `[can]` and `[imu]` counters in the robot log are unchanged by the probes; record the sidecars in the README.

## 5. Integration check

- [ ] 5.1 Run `openspec validate canbed-probe-capture --strict`; verify it passes and the design's Open Question records what the first board showed about the interrupt pin and crystal.
