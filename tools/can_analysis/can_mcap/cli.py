"""Command line: python -m can_mcap --motor A.csv --imu B.csv -o session.mcap"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .convert import Options, convert

DEFAULT_CONFIG = Path(__file__).resolve().parents[3] / "config" / "config.yaml"


def _kv(text: str, cast):
    k, _, v = text.partition("=")
    if not _ or not k or not v:
        raise argparse.ArgumentTypeError(f"expected KEY=VALUE, got {text!r}")
    return k.strip(), cast(v.strip())


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="can_mcap", description="Convert bus-analyser CSV captures of the Kuavo CAN buses into one MCAP file.")
    p.add_argument("--motor", metavar="CSV", help="capture of the motor bus (ids 1..10, 0x11..0x1A, 0x7FF)")
    p.add_argument("--imu", metavar="CSV", help="capture of the IMU bus (0x515..0x517)")
    p.add_argument("-o", "--output", default="session.mcap", help="output file (default session.mcap)")
    p.add_argument("--date", metavar="YYYY-MM-DD", help="capture date; default: each input file's modification date")
    p.add_argument("--config", default=str(DEFAULT_CONFIG), help=f"robot config for motor types (default {DEFAULT_CONFIG})")
    p.add_argument("--limits", metavar="ID=TYPE", action="append", default=[], type=lambda s: _kv(s, str),
                   help="motor type override for one id, e.g. 3=DM10010L (repeatable)")
    p.add_argument("--bitrate", metavar="BUS=N", action="append", default=[], type=lambda s: _kv(s, int),
                   help="recorded bitrate per bus for the metadata, bus is motor or imu (default 1000000)")
    p.add_argument("--gap-ms", type=float, default=2.0, help="command-burst gap for /joints/* (default 2.0)")
    p.add_argument("--imu-base-id", type=lambda s: int(s, 0), default=0x515, help="first IMU frame id (default 0x515)")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if not args.motor and not args.imu:
        build_parser().error("give --motor and/or --imu")
    opt = Options(motor_csv=args.motor, imu_csv=args.imu, output=args.output, date=args.date, config=args.config,
                  overrides={int(k): v for k, v in args.limits}, gap_ms=args.gap_ms, imu_base_id=args.imu_base_id)
    for bus, n in args.bitrate:
        opt.bitrates[bus] = n
    try:
        summary = convert(opt)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(f"wrote {summary['output']}")
    for bus in summary["rows"]:
        print(f"  {bus}: {summary['rows'][bus]} rows, {summary['skipped'][bus]} skipped")
        for w in summary["warnings"][bus]:
            print(f"    warning: {w}")
    if summary["imu_incomplete_cycles"]:
        print(f"  imu: {summary['imu_incomplete_cycles']} incomplete cycles")
    for topic, n in sorted(summary["channels"].items()):
        print(f"  {topic}: {n}")
    return 0
