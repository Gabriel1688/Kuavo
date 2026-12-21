# Tasks

## 1. Package skeleton and dependencies

- [x] 1.1 Create `tools/can_analysis/` with `can_mcap/__init__.py`, `requirements.txt` pinning `mcap` and `zstandard`, a `README.md` with venv creation, install and the run command, and `.gitignore` for `.venv/`; verify `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt` succeeds on this VM and `.venv/bin/python -c "import mcap, zstandard"` exits 0.

## 2. Reader and time base (spec: captures are read as exported; one time-ordered file)

- [x] 2.1 Implement `reader.py`: open as GBK, fall back to utf-8 then latin-1 with a warning; skip the header; parse by column position into `Frame(bus, sn, t_of_day_ms, can_id, dlc, data)`; skip rows whose DLC and payload disagree or whose fields do not parse, counting them; verify with the user's 21 sample rows that 21 frames parse and a deliberately corrupted row is counted and skipped.
- [x] 2.2 Implement `timebase.py`: `--date` or file mtime for the date, time-of-day to ns, add one day on a backward step, spread frames sharing a millisecond by serial-number order within that millisecond; verify the 21 sample frames at `00:14:15.651` get strictly increasing times all inside that millisecond.

## 3. Decoders and limits (spec: frames decode as the robot decodes them)

- [x] 3.1 Implement `limits.py`: read `motor.types` and `motor.legs.*.device_ids` and `motor_type` from `config/config.yaml` with a minimal key parser, `--limits ID=TYPE` override; verify ids 1 to 10 map to DM8009 with 12.5, 45, 54 from the committed config and an override to DM10010L yields 12.5, 25, 200.
- [x] 3.2 Implement `decoders.py`: `uint_to_double` and its inverse; IMU cycle assembly (`0x515` starts a cycle, emit on `0x517`); MIT command decode and the four control payloads; feedback decode with status names; `0x7FF` register decode with the uint32 register set; verify the IMU sample gives gyro x 0.016994 and gyro y -0.011422, and that encoding q 1.25, dq -3.0, kp 70, kd 4, tau 10 with the inverse formula and decoding returns the same integers.
- [x] 3.3 Add a one-line cross-reference comment to `lib/imu/ImuReader.cpp`, `lib/motor/Motor.cpp` and `lib/motor/DmFrame.h` naming `tools/can_analysis/can_mcap/decoders.py`; verify the tree still builds.

## 4. Writer and CLI (spec: the file describes itself)

- [x] 4.1 Implement `writer.py`: JSON schemas for `/imu`, `/motor/<id>/cmd`, `/motor/<id>/fb`, `/motor/params`, `/can/raw`, `/joints/cmd`, `/joints/state`; channels created on first use; zstd chunks; metadata with joint map, limits per id, per-bus source file and bitrate, capture date, converter git revision, burst-grouping rule; verify a written file passes `mcap` library's summary read and every channel has a schema.
- [x] 4.2 Implement the burst grouping for `/joints/cmd` and `/joints/state` (gap threshold flag, default 2 ms) and the merge-sort of all frames by log time before writing; verify on the fixture that log times are non-decreasing and each joints message holds 10 entries or explicit nulls.
- [x] 4.3 Implement `cli.py` (`python -m can_mcap --motor A.csv --imu B.csv -o session.mcap [--date] [--limits] [--bitrate BUS=N] [--gap-ms]`) with a run summary (rows, skipped, messages per channel); verify `--help` works and a run with only `--imu` produces a file with IMU and raw channels only.

## 5. Fixture and check

- [x] 5.1 Build `fixtures/imu.csv` from the user's 21 sample rows and `fixtures/motor.csv` with two command bursts for ids 1 to 10, feedback for each, one enable payload, one `0x7FF` read, encoded with the inverse formulas and the analyser's column format, timestamps overlapping the IMU rows; verify both parse with zero skipped rows.
- [x] 5.2 Write `test_convert.py` (unittest) covering the spec scenarios: header ignored, malformed row skipped, IMU values, MIT round trip, control payloads, feedback status names, register decode, merge order, within-millisecond spreading, raw channel count equals parsed rows, schema on every channel, metadata keys; verify `.venv/bin/python -m unittest` passes.
- [x] 5.3 Run the converter on the fixtures and read the result back with the mcap library; verify channel counts match the fixture contents and record the summary line in the README.

## 6. Integration check

- [x] 6.1 Run `openspec validate can-capture-to-mcap --strict`; verify it passes and the design's Open Questions still reflect whether a real capture pair was provided.
