# can_analysis: bus-analyser CSV to MCAP

Offline converter. One CSV per bus from one analyser session in, one MCAP
file out, JSON-encoded channels with JSON schemas and zstd chunks. Opens in
Foxglove Studio, PlotJuggler, or the `mcap` Python library on any machine.

## Install (Linux, Python 3.12)

```bash
cd tools/can_analysis
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

## Run

```bash
.venv/bin/python -m can_mcap --motor motor.csv --imu imu.csv -o session.mcap
# options: --date YYYY-MM-DD   capture date (default: input file's modification date)
#          --limits ID=TYPE    motor type override, e.g. --limits 3=DM10010L
#          --bitrate BUS=N     recorded bitrate per bus (default 1000000)
#          --gap-ms N          command-burst gap for /joints/* (default 2.0)
#          --config PATH       robot config (default ../../config/config.yaml)
```

Either input may be omitted; the file then holds that bus's channels only.

## What is in the file

| Channel | One message per | Fields |
|---|---|---|
| `/imu` | three-frame IMU cycle (0x515..0x517) | gyro x y z (rad/s), acc x y z (g) |
| `/motor/<id>/cmd` | frame on ID 1..10 | kind (mit, enable, disable, set_zero, clear_error), q, dq, kp, kd, tau |
| `/motor/<id>/fb` | frame on ID 0x11..0x1A | status, status_name, q, dq, tau, t_mos, t_rotor |
| `/motor/params` | frame on ID 0x7FF with byte 2 = 0x33 or 0x55 | motor_id, rid, rid_name, op (read/write), value |
| `/can/raw` | every parsed input row | bus, sn, can_id, dlc, data (hex) |
| `/joints/cmd`, `/joints/state` | command burst (see metadata `joints_rule`) | 10-element arrays, null where a motor did not appear |

Metadata keys: `joint_map`, `motor_limits`, `sources` (file, bus, bitrate,
rows, skipped), `capture_date`, `converter_revision`, `joints_rule`.

## Check

```bash
.venv/bin/python -m can_mcap --motor fixtures/motor.csv --imu fixtures/imu.csv -o session.mcap --date 2026-12-21
# wrote session.mcap
#   motor: 52 rows, 0 skipped
#   imu: 21 rows, 0 skipped
#   /can/raw: 73  /imu: 6  /joints/cmd: 2  /joints/state: 2  /motor/<1..10>/cmd: 3 each  /motor/<1..10>/fb: 2 each  /motor/params: 2
```

The fixtures are synthesised: `fixtures/imu.csv` is the analyser's own rows
from a bench capture, `fixtures/motor.csv` is built with the robot's encoding
formulas (two command bursts, feedback, one enable per motor, one register
read and one write). Unit tests, 18 cases over the spec scenarios:

```bash
.venv/bin/python -m unittest discover -s tools/can_analysis -p 'test_*.py'
```

## Capturing with CANBed probes (instead of the Windows analyser)

`canbed_log` reads one or two CANBed RP2040 probes (firmware in
`tools/canbed_probe`) and writes the same CSV layout the converter reads,
with microsecond time of day, plus a sidecar summary per bus.

```bash
.venv/bin/python -m can_mcap.canbed_log --port /dev/ttyACM0 --port /dev/ttyACM1 --out-dir captures/run1
#   Ctrl-C stops; writes motor.csv, imu.csv, motor.summary.json, imu.summary.json
#   --record-raw   also keep each probe's binary stream as <bus>.bin for replay
#   --start ISO    wall time of the first frame (default: now)
.venv/bin/python -m can_mcap.canbed_log --replay captures/run1/imu.bin --bus imu --out-dir out/
.venv/bin/python -m can_mcap --motor captures/run1/motor.csv --imu captures/run1/imu.csv -o run1.mcap
```

Probes are matched to files by the bus label in their handshake, not by port
order. Both files take their time from this host's clock, paired with each
probe's microsecond counter at its first frame, so the converter merges them
as one session. The CSV serial number is the probe's frame counter: a gap is a
frame the probe lost, and the sidecar counts gaps, controller overflows
(`rx_overflow`), USB queue drops (`host_drop`), CRC failures and the clock
offset. The converter reads the microsecond timestamps at millisecond
precision today (its reader truncates the fraction).
