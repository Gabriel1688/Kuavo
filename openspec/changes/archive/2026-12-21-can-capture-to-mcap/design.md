# Design

## Context

See proposal.md, Why. Facts that shape the approach:

- `tools/imuSimulator.cpp` already parses this analyser CSV for its replay mode: quoted fields, ID in column 6 as `0X515`, DLC in column 8, hex payload in column 9, header skipped. The headers in the user's sample are mojibake, so column names cannot be relied on.
- Frame layouts: `lib/imu/ImuReader.cpp` (three frames, two float32 each, gyro then acc), `lib/motor/Motor.cpp` (`setMitControl` packing, `parseMotorStateData`, `parseMotorParamData`), `lib/motor/DmFrame.h` (control payloads), `lib/motor/Common.h` (`MOTOR_LIMIT_PARAMS`), `config/config.yaml` (`motor.types`, `motor.legs` with device ids). `tools/DamiaoSimulator.cpp` names the status nibble values.
- Timestamps are `HH:MM:SS.mmm`, 1 ms resolution, about 2.7 frames per millisecond at full load; the serial number is strictly increasing. Both buses were captured in one analyser session, so they share the clock. Both run classic CAN at 1 Mbit/s today.
- The VM has Python 3.12, pip and the `mcap` 1.7 and `zstandard` 0.26 wheels resolve. No Python exists in the Kuavo repo yet.
- Consumers: Foxglove Studio and PlotJuggler on Windows, both of which read MCAP with JSON-encoded messages and JSON schemas; later Python scripts via the mcap library.

Diagram style: lightweight C4-inspired, ASCII. One container diagram answers the real question, which is where the boundaries sit between the analyser, the converter and the viewers; the converter's internals are a handful of modules, listed rather than drawn.

### Container diagram

```
  +---------------------------+        +-------------------------------------------+
  | Bus analyser (Windows)    |        | Kuavo repo, Linux                          |
  |  channel A: motor bus     |  csv   |  tools/can_analysis/  (Python 3.12)        |
  |  channel B: IMU bus       |------->|    reader    csv rows -> Frame(bus,sn,t,id,|
  |  one session, one clock   |        |              dlc,bytes)                    |
  +---------------------------+        |    timebase  ms + sn -> ns, date, midnight |
                                       |    decoders  imu / mit cmd / fb / params   |
            config/config.yaml ------->|    limits    motor type per id             |
            (motor.types, motor.legs)  |    writer    mcap: schemas, channels,      |
                                       |              metadata, zstd chunks         |
                                       +--------------------+----------------------+
                                                            | session.mcap
                                                            v
                                       +-------------------------------------------+
                                       | Any machine                                |
                                       |  Foxglove Studio | PlotJuggler | mcap lib  |
                                       +-------------------------------------------+
```

- Boundary: the converter owns decoding and the file layout; it never touches the analyser or the viewers, and it needs nothing from the robot at run time except the config file for motor types.
- Responsibilities: `reader` is format knowledge of the analyser export; `decoders` is frame knowledge copied from the robot source; `writer` is MCAP knowledge. Keeping them apart means a new input format or a new encoding touches one module.
- Key relationship: the decoders are a Python copy of C++ truth. The mitigation is a cross-reference comment in each C++ file, the converter revision in the metadata, and a fixture whose expected values were computed from the C++ formulas.
- Assumption: analyser exports of both channels use the same column order. If a future export differs, `reader` grows a second column map selected by a flag.

## Goals / Non-Goals

**Goals:**
- One command turns a session's captures into one MCAP that opens in Foxglove and PlotJuggler without any robot code.
- Decoded values equal to what the robot would compute from the same bytes.
- Every input frame preserved in the file, decoded or not.
- A fixture-based check that runs on this VM without hardware.

**Non-Goals:**
- Plots, statistics or any analysis inside the tool.
- Reading `candump` logs or any other capture format.
- Real-time logging in the robot process, FlatBuffers or Protobuf, CAN FD, Windows packaging.

## Decisions

**D1. JSON message encoding with JSON schemas, zstd chunks.**
No code generation, readable with a text tool when a value looks wrong, and both target viewers decode it. Protobuf would be about four times smaller but needs generated classes; analyser captures are minutes long, so size is not the constraint. User decision 2026-12-21.

**D2. Per-frame channels are the primary layer; aggregated joint channels are derived.**
`/motor/<id>/cmd` and `/motor/<id>/fb` carry one message per frame, so nothing is interpreted. `/joints/cmd` and `/joints/state` with 10-element arrays are built on top by grouping: a command burst starts at the first command frame after a gap of more than 2 ms on the motor bus and collects one command per id; the matching state message collects the first feedback per id after that burst. The rule is stated in the metadata. Alternative: arrays only. Rejected because a missing or duplicated frame would then be invisible.

**D3. One file per bus, tagged on the command line, merged by the shared clock.**
`--motor PATH` and `--imu PATH`, either optional, both from one session. The reader attaches the bus tag to each frame; the writer merge-sorts by log time. No cross-file alignment heuristics, because the analyser clock is common. A single input yields a file with that bus's channels only.

**D4. Timestamps: millisecond plus serial-number spreading, per file.**
Within one millisecond, the k-th of n frames gets `t_ms + k * 1 ms / n`, which keeps order and stays inside the millisecond. The date comes from `--date YYYY-MM-DD`, else the input file's modification date; a time-of-day that decreases from one row to the next adds one day. `publish_time` equals `log_time`. Alternative: index by serial number alone. Rejected because the viewers want real time and the two buses must align.

**D5. Motor type per id from `config/config.yaml`, overridable.**
`motor.legs.*.device_ids` and `motor_type` give the id to type map, `motor.types` the limits; `--limits ID=TYPE` overrides one id. The yaml is read with a minimal parser for these keys to avoid a PyYAML dependency; if the file layout changes, the flag still works.

**D6. Decoding formulas transcribed with a round-trip check.**
`uint_to_double(x, lo, hi, bits) = lo + x * (hi - lo) / ((1 << bits) - 1)`, as in the robot. The fixture encodes known physical values with the inverse formula, so the test proves the pair, not a single direction. Status nibble names from `DamiaoSimulator.cpp`.

**D7. Layout and dependencies.**
`tools/can_analysis/` with `can_mcap/` package (`reader.py`, `timebase.py`, `decoders.py`, `limits.py`, `writer.py`, `cli.py`), `requirements.txt` pinning `mcap` and `zstandard`, `fixtures/`, `test_convert.py` runnable with plain `python -m unittest`, and a `README.md` with the one-line install and run. A venv under `tools/can_analysis/.venv` is documented, not committed.

## Risks / Trade-offs

- [Decoders drift from the C++] → cross-reference comments in `ImuReader.cpp`, `Motor.cpp` and `DmFrame.h` naming `decoders.py`; converter git revision in metadata; fixture values derived from the C++ formulas.
- [Analyser export columns differ between its versions] → column map in one place with a flag to select; the reader reports how many rows it could not parse rather than silently dropping them.
- [Burst grouping in D2 mis-assigns a frame when the bus is saturated] → the per-frame channels remain the truth; the grouping rule is in metadata and the gap threshold is a flag.
- [Midnight wrap or a paused capture looks like a wrap] → only a backward step in time-of-day adds a day; a forward gap is just a gap.
- [GBK decode fails on a utf-8 export] → try GBK, then utf-8, then latin-1 with a warning; only the header is affected since data fields are ASCII.

## Migration Plan

New tool, nothing to migrate. Rollback is deleting the directory.

## Open Questions

- A real pair of capture files from the probing tool would make a better fixture than the synthesised one; the synthesised fixture is used until one is provided.
