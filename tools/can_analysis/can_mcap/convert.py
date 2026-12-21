"""Conversion pipeline: frames -> decoded messages -> MCAP (design D2, D3, D4)."""

from __future__ import annotations

import dataclasses
import datetime as _dt
import subprocess
from pathlib import Path
from typing import Optional

from . import __version__, decoders as d
from .limits import MotorLimits
from .reader import Frame, ReadStats, read_frames
from .timebase import assign_times, date_for_file, merge_by_time
from .writer import NUM_JOINTS, McapOut

JOINTS_RULE = ("A command burst starts at the first MIT command frame on the motor bus after a gap of more than "
               "gap_ms since the previous motor-bus frame, and collects the first command per motor id until the "
               "next burst starts. /joints/state holds the first feedback per motor id received after that burst "
               "began and before the next one. Joint index i is motor id i+1 (0..4 left leg, 5..9 right leg).")


def _ms_to_text(ms: int) -> str:
    s, ms = divmod(ms, 1000)
    h, s = divmod(s, 3600)
    m, s = divmod(s, 60)
    return f"{h:02d}:{m:02d}:{s:02d}.{ms:03d}"


def converter_revision() -> str:
    try:
        rev = subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                             cwd=Path(__file__).resolve().parent, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        rev = ""
    return f"can_mcap {__version__}" + (f" @ {rev}" if rev else "")


class _Burst:
    def __init__(self, index: int, t_ns: int):
        self.index = index
        self.t_ns = t_ns
        self.cmd: dict[int, d.MitCommand] = {}
        self.fb: dict[int, d.Feedback] = {}

    def cmd_payload(self) -> dict:
        def col(attr: str) -> list[Optional[float]]:
            return [getattr(self.cmd[i + 1], attr) if (i + 1) in self.cmd else None for i in range(NUM_JOINTS)]
        return {"burst_index": self.index, "q": col("q"), "dq": col("dq"), "kp": col("kp"), "kd": col("kd"), "tau": col("tau")}

    def state_payload(self) -> dict:
        def col(attr: str) -> list:
            return [getattr(self.fb[i + 1], attr) if (i + 1) in self.fb else None for i in range(NUM_JOINTS)]
        return {"burst_index": self.index, "q": col("q"), "dq": col("dq"), "tau": col("tau"),
                "status": col("status"), "t_mos": col("t_mos"), "t_rotor": col("t_rotor")}


@dataclasses.dataclass
class Options:
    motor_csv: Optional[str] = None
    imu_csv: Optional[str] = None
    output: str = "session.mcap"
    date: Optional[str] = None
    config: Optional[str] = None
    overrides: dict[int, str] = dataclasses.field(default_factory=dict)
    bitrates: dict[str, int] = dataclasses.field(default_factory=lambda: {"motor": 1_000_000, "imu": 1_000_000})
    gap_ms: float = 2.0
    imu_base_id: int = d.IMU_BASE_ID


def convert(opt: Options) -> dict:
    inputs = {b: p for b, p in (("motor", opt.motor_csv), ("imu", opt.imu_csv)) if p}
    if not inputs:
        raise ValueError("at least one of --motor or --imu is required")
    limits = MotorLimits(opt.config, opt.overrides)
    stats: dict[str, ReadStats] = {}
    streams: list[list[tuple[int, Frame]]] = []
    dates: dict[str, str] = {}
    for bus, path in inputs.items():
        st = ReadStats()
        frames = read_frames(path, bus, st)
        stats[bus] = st
        date = date_for_file(path, opt.date)
        dates[bus] = date.isoformat()
        streams.append(assign_times(frames, date))
    ordered = merge_by_time(streams)

    out = McapOut(opt.output)
    imu = d.ImuAssembler(opt.imu_base_id)
    gap_ns = int(opt.gap_ms * 1_000_000)
    last_motor_ns: Optional[int] = None
    burst: Optional[_Burst] = None
    burst_count = 0

    def flush_burst() -> None:
        if burst is not None:
            out.write("/joints/cmd", "kuavo.JointsCmd", burst.t_ns, burst.cmd_payload())
            out.write("/joints/state", "kuavo.JointsState", burst.t_ns, burst.state_payload())

    for t_ns, f in ordered:
        out.write("/can/raw", "kuavo.CanRaw", t_ns, {
            "bus": f.bus, "sn": f.sn, "can_id": f.can_id, "dlc": f.dlc, "data": f.data.hex(" "),
            "frame_format": f.frame_format, "time_of_day": _ms_to_text(f.t_of_day_ms)})
        if f.bus == "imu" or imu.accepts(f.can_id):
            if imu.accepts(f.can_id):
                sample = imu.feed(f.can_id, f.data)
                if sample is not None:
                    out.write("/imu", "kuavo.Imu", t_ns, {
                        "gyro_x": sample.gyro[0], "gyro_y": sample.gyro[1], "gyro_z": sample.gyro[2],
                        "acc_x": sample.acc[0], "acc_y": sample.acc[1], "acc_z": sample.acc[2]})
            continue
        # motor bus
        if d.is_command_id(f.can_id):
            cmd = d.decode_command(f.data, limits.for_id(f.can_id))
            out.write(f"/motor/{f.can_id}/cmd", "kuavo.MotorCmd", t_ns, {"motor_id": f.can_id, **dataclasses.asdict(cmd)})
            if cmd.kind == "mit":
                new_burst = burst is None or (last_motor_ns is not None and t_ns - last_motor_ns > gap_ns)
                if new_burst:
                    flush_burst()
                    burst = _Burst(burst_count, t_ns)
                    burst_count += 1
                if burst is not None:
                    burst.cmd.setdefault(f.can_id, cmd)
        elif d.is_feedback_id(f.can_id):
            fb = d.decode_feedback(f.can_id, f.data, limits.for_id(f.can_id - d.FEEDBACK_OFFSET))
            if fb is not None:
                out.write(f"/motor/{fb.motor_id}/fb", "kuavo.MotorFb", t_ns, dataclasses.asdict(fb))
                if burst is not None:
                    burst.fb.setdefault(fb.motor_id, fb)
        elif f.can_id == d.BROADCAST_ID:
            pm = d.decode_param(f.data)
            if pm is not None:
                out.write("/motor/params", "kuavo.MotorParam", t_ns, dataclasses.asdict(pm))
        last_motor_ns = t_ns
    flush_burst()

    out.metadata("kuavo", {
        "joint_map": {str(i): f"motor_id {i + 1}, {'left' if i < 5 else 'right'} leg" for i in range(NUM_JOINTS)},
        "motor_limits": limits.as_metadata(),
        "limits_source": limits.source,
        "sources": {bus: {"file": str(Path(p).name), "bus": bus, "bitrate": opt.bitrates.get(bus, 1_000_000),
                          "rows": stats[bus].rows, "skipped": stats[bus].skipped, "encoding": stats[bus].encoding,
                          "capture_date": dates[bus]} for bus, p in inputs.items()},
        "capture_date": opt.date or ",".join(sorted(set(dates.values()))),
        "converter_revision": converter_revision(),
        "joints_rule": JOINTS_RULE.replace("gap_ms", f"{opt.gap_ms} ms"),
        "imu_incomplete_cycles": imu.incomplete_cycles,
    })
    out.finish()
    return {"output": opt.output, "channels": dict(out.counts),
            "rows": {b: s.rows for b, s in stats.items()}, "skipped": {b: s.skipped for b, s in stats.items()},
            "warnings": {b: s.warnings or [] for b, s in stats.items()}, "imu_incomplete_cycles": imu.incomplete_cycles}
