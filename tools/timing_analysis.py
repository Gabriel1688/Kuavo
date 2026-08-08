#!/usr/bin/env python3
"""
timing_analysis.py

Correlate Kuavo leg enable/disable events with DamiaoSimulator motor events
and measure end-to-end command-to-simulator delay from log files.

Usage:
    python3 tools/timing_analysis.py
    python3 tools/timing_analysis.py --log-dir /path/to/logs --from "2026-08-08 02:18:46"

It reads:
  - kuavo*.log   (Kuavo main log)
  - left*.log    (left leg DamiaoSimulator, motors 0x01-0x06)
  - right*.log   (right leg DamiaoSimulator, motors 0x07-0x0c)
"""

import argparse
import glob
import os
import re
import sys
from collections import defaultdict
from datetime import datetime, timedelta


DEFAULT_LOG_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "cmake-build-debug",
    "logs",
)

LEFT_MOTOR_IDS = {1, 2, 3, 4, 5, 6}
RIGHT_MOTOR_IDS = {7, 8, 9, 10, 11, 12}

LOG_TS_RE = re.compile(r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\]")
KUAVO_EVENT_RE = re.compile(
    r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\].*\[(Left|Right)\] Leg  is (Enabled|Disabled)\."
)
SIM_EVENT_RE = re.compile(
    r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3})\].*Motor \[0x([0-9a-fA-F]+)\], (ENABLED|DISABLED)"
)
MOTOR_STATS_RE = re.compile(
    r"\[motor_stats\]\s+(Left|Right)\s+id=(\d+)\s+sent=(\d+)\s+recv=(\d+)\s+missing=(\d+)\s+responsive=(\d+)"
)


def extract_motor_stats(lines):
    """Accumulate per-motor feedback metrics from [motor_stats] log lines."""
    stats = {}
    for dt, line in lines:
        m = MOTOR_STATS_RE.search(line)
        if not m:
            continue
        leg = m.group(1)
        motor_id = int(m.group(2))
        sent = int(m.group(3))
        recv = int(m.group(4))
        missing = int(m.group(5))
        responsive = int(m.group(6))
        key = (leg, motor_id)
        if key not in stats:
            stats[key] = {
                "first_time": dt,
                "last_time": dt,
                "last_sent": sent,
                "last_recv": recv,
                "last_missing": missing,
                "last_responsive": responsive,
                "responsive_start": dt if responsive == 0 else None,
                "max_unresponsive_ms": 0.0,
            }
        else:
            s = stats[key]
            if s["last_responsive"] == 0:
                if responsive == 1:
                    # Guard against a 1 -> 0 transition that happened before
                    # the first log sample (responsive_start would be None).
                    if s["responsive_start"] is None:
                        s["responsive_start"] = s["first_time"]
                    duration = (dt - s["responsive_start"]).total_seconds() * 1000.0
                    s["max_unresponsive_ms"] = max(s["max_unresponsive_ms"], duration)
                    s["responsive_start"] = None
            else:
                if responsive == 0:
                    s["responsive_start"] = dt
            s["last_time"] = dt
            s["last_sent"] = sent
            s["last_recv"] = recv
            s["last_missing"] = missing
            s["last_responsive"] = responsive

    # Close out any unresponsive period that reaches the end of the log
    for s in stats.values():
        if s["last_responsive"] == 0 and s["responsive_start"] is not None:
            duration = (s["last_time"] - s["responsive_start"]).total_seconds() * 1000.0
            s["max_unresponsive_ms"] = max(s["max_unresponsive_ms"], duration)
    return stats


def print_motor_stats_report(stats):
    """Print a per-motor table of cumulative feedback metrics."""
    print("\nPer-motor feedback metrics (from [motor_stats] log lines):")
    print(
        f"  {'Leg':<6} {'Motor':<6} {'Sent':<12} {'Recv':<12} {'Missing':<10} {'MaxUnresponsiveMs':<18}"
    )
    for (leg, motor_id), s in sorted(stats.items()):
        print(
            f"  {leg:<6} {motor_id:<6} {s['last_sent']:<12} {s['last_recv']:<12} "
            f"{s['last_missing']:<10} {s['max_unresponsive_ms']:<18.1f}"
        )


def parse_time(ts: str) -> datetime:
    """Parse log timestamp like '2026-08-08 02:21:41.420'."""
    return datetime.strptime(ts, "%Y-%m-%d %H:%M:%S.%f")


def read_lines_sorted(files, start=None, end=None):
    """Read all matching log files and yield (datetime, line) sorted by time."""
    lines = []
    for f in files:
        if not os.path.exists(f):
            continue
        try:
            with open(f, "r", errors="ignore") as fp:
                for line in fp:
                    line = line.strip()
                    if not line:
                        continue
                    m = LOG_TS_RE.match(line)
                    if not m:
                        continue
                    dt = parse_time(m.group(1))
                    if start is not None and dt < start:
                        continue
                    if end is not None and dt > end:
                        continue
                    lines.append((dt, line))
        except OSError as e:
            print(f"Warning: could not read {f}: {e}", file=sys.stderr)
    lines.sort(key=lambda x: x[0])
    return lines


def extract_kuavo_events(lines):
    """Find [Left]/[Right] Leg is Enabled/Disabled events."""
    events = []
    for dt, line in lines:
        m = KUAVO_EVENT_RE.search(line)
        if m:
            events.append(
                {
                    "time": dt,
                    "leg": m.group(2),
                    "action": m.group(3),
                    "line": line,
                }
            )
    return events


def extract_sim_events(lines, motor_ids):
    """Find motor enable/disable events for a specific leg."""
    events = []
    for dt, line in lines:
        m = SIM_EVENT_RE.search(line)
        if not m:
            continue
        mid = int(m.group(2), 16)
        if mid in motor_ids:
            events.append(
                {
                    "time": dt,
                    "motor": mid,
                    "action": m.group(3).capitalize(),
                    "line": line,
                }
            )
    return events


def group_sim_events(events):
    """Group consecutive motor events with the same action and same ms timestamp."""
    if not events:
        return []
    blocks = []
    current = [events[0]]
    for e in events[1:]:
        prev = current[-1]
        if (
            e["action"] == prev["action"]
            and e["time"] == prev["time"]
            and e["motor"] == prev["motor"] + 1
        ):
            current.append(e)
        else:
            blocks.append(
                {
                    "time": current[0]["time"],
                    "action": current[0]["action"],
                    "motors": [x["motor"] for x in current],
                    "count": len(current),
                }
            )
            current = [e]
    blocks.append(
        {
            "time": current[0]["time"],
            "action": current[0]["action"],
            "motors": [x["motor"] for x in current],
            "count": len(current),
        }
    )
    return blocks


def match_chronological(kuavo_events, sim_blocks, leg_name, max_window_ms=100):
    """Match Kuavo leg events to complete 6-motor simulator blocks in chronological order."""
    leg_ke = [ke for ke in kuavo_events if ke["leg"] == leg_name]
    blocks = [b for b in sim_blocks if b["count"] == 6]
    matched = []
    unmatched = []
    bi = 0
    window = timedelta(milliseconds=max_window_ms)
    for ke in leg_ke:
        while bi < len(blocks) and blocks[bi]["time"] < ke["time"] - window:
            bi += 1
        if bi < len(blocks) and blocks[bi]["action"] == ke["action"]:
            dt_ms = (blocks[bi]["time"] - ke["time"]).total_seconds() * 1000.0
            if abs(dt_ms) <= max_window_ms:
                matched.append(
                    {
                        "kuavo_time": ke["time"],
                        "sim_time": blocks[bi]["time"],
                        "delay_ms": dt_ms,
                        "action": ke["action"],
                    }
                )
                bi += 1
                continue
        unmatched.append(ke)
    return matched, unmatched


def compute_stats(values):
    if not values:
        return {}
    s = sorted(values)
    n = len(s)
    return {
        "count": n,
        "min": s[0],
        "max": s[-1],
        "mean": sum(s) / n,
        "median": s[n // 2],
        "p95": s[int(n * 0.95)] if n > 1 else s[0],
        "p99": s[int(n * 0.99)] if n > 1 else s[0],
    }


def print_delay_distribution(delays):
    bins = defaultdict(int)
    for d in delays:
        if d < -100:
            bins["< -100ms"] += 1
        elif d < -50:
            bins["-100..-50ms"] += 1
        elif d < -10:
            bins["-50..-10ms"] += 1
        elif d < -1:
            bins["-10..-1ms"] += 1
        elif d <= 1:
            bins["0..1ms"] += 1
        elif d <= 10:
            bins["1..10ms"] += 1
        elif d <= 50:
            bins["10..50ms"] += 1
        elif d <= 100:
            bins["50..100ms"] += 1
        else:
            bins["> 100ms"] += 1

    for k in [
        "< -100ms",
        "-100..-50ms",
        "-50..-10ms",
        "-10..-1ms",
        "0..1ms",
        "1..10ms",
        "10..50ms",
        "50..100ms",
        "> 100ms",
    ]:
        if bins[k]:
            print(f"    {k}: {bins[k]}")


def report(matched, unmatched, name, sample_count=5):
    print(f"\n{name} leg:")
    print(f"  matched pairs: {len(matched)}")
    print(f"  unmatched Kuavo events: {len(unmatched)}")
    if not matched:
        return

    delays = [m["delay_ms"] for m in matched]
    stats = compute_stats(delays)
    print(f"  min delay:    {stats['min']:.3f} ms")
    print(f"  max delay:    {stats['max']:.3f} ms")
    print(f"  mean delay:   {stats['mean']:.3f} ms")
    print(f"  median delay: {stats['median']:.3f} ms")
    print(f"  p95 delay:    {stats['p95']:.3f} ms")
    print(f"  p99 delay:    {stats['p99']:.3f} ms")

    print(f"  first {sample_count} matches:")
    for m in matched[:sample_count]:
        print(
            f"    {m['action']:8s}  "
            f"Kuavo={m['kuavo_time'].strftime('%H:%M:%S.%f')[:-3]}  "
            f"Sim={m['sim_time'].strftime('%H:%M:%S.%f')[:-3]}  "
            f"delay={m['delay_ms']:+.3f} ms"
        )
    print(f"  last {sample_count} matches:")
    for m in matched[-sample_count:]:
        print(
            f"    {m['action']:8s}  "
            f"Kuavo={m['kuavo_time'].strftime('%H:%M:%S.%f')[:-3]}  "
            f"Sim={m['sim_time'].strftime('%H:%M:%S.%f')[:-3]}  "
            f"delay={m['delay_ms']:+.3f} ms"
        )

    print("  delay distribution:")
    print_delay_distribution(delays)


def analyze(log_dir, start=None, end=None, max_window_ms=100):
    kuavo_files = sorted(glob.glob(os.path.join(log_dir, "kuavo*.log")))
    left_files = sorted(glob.glob(os.path.join(log_dir, "left*.log")))
    right_files = sorted(glob.glob(os.path.join(log_dir, "right*.log")))

    if not kuavo_files:
        print(f"No kuavo*.log files found in {log_dir}", file=sys.stderr)
        return 1
    if not left_files or not right_files:
        print(f"No left*.log or right*.log files found in {log_dir}", file=sys.stderr)

    print(f"Log directory: {log_dir}")
    print(f"  kuavo: {kuavo_files}")
    print(f"  left:  {left_files}")
    print(f"  right: {right_files}")
    if start:
        print(f"  from:  {start}")
    if end:
        print(f"  to:    {end}")
    print()

    kuavo_lines = read_lines_sorted(kuavo_files, start, end)
    left_lines = read_lines_sorted(left_files, start, end)
    right_lines = read_lines_sorted(right_files, start, end)

    kuavo_events = extract_kuavo_events(kuavo_lines)
    print(f"Total Kuavo leg events: {len(kuavo_events)}")
    for leg in ["Left", "Right"]:
        for action in ["Enabled", "Disabled"]:
            n = sum(1 for e in kuavo_events if e["leg"] == leg and e["action"] == action)
            print(f"  {leg} {action}: {n}")

    left_sim = extract_sim_events(left_lines, LEFT_MOTOR_IDS)
    right_sim = extract_sim_events(right_lines, RIGHT_MOTOR_IDS)
    left_blocks = group_sim_events(left_sim)
    right_blocks = group_sim_events(right_sim)

    print(f"\nLeft simulator motor events: {len(left_sim)}")
    print(f"Right simulator motor events: {len(right_sim)}")
    print(
        f"Left 6-motor blocks: {sum(1 for b in left_blocks if b['count'] == 6)}  "
        f"(incomplete: {sum(1 for b in left_blocks if b['count'] != 6)})"
    )
    print(
        f"Right 6-motor blocks: {sum(1 for b in right_blocks if b['count'] == 6)}  "
        f"(incomplete: {sum(1 for b in right_blocks if b['count'] != 6)})"
    )

    left_matched, left_unmatched = match_chronological(
        kuavo_events, left_blocks, "Left", max_window_ms
    )
    right_matched, right_unmatched = match_chronological(
        kuavo_events, right_blocks, "Right", max_window_ms
    )

    report(left_matched, left_unmatched, "Left")
    report(right_matched, right_unmatched, "Right")

    # Per-motor feedback loss metrics
    motor_stats = extract_motor_stats(kuavo_lines)
    print_motor_stats_report(motor_stats)

    # Inter-leg timing: how far apart are left and right simulator blocks
    # for the same action and same millisecond timestamp?
    print("\nInter-leg timing (left sim - right sim, same ms + action):")
    pair_count = 0
    pair_diffs = []
    for lb in left_blocks:
        if lb["count"] != 6:
            continue
        for rb in right_blocks:
            if rb["count"] == 6 and rb["action"] == lb["action"] and rb["time"] == lb["time"]:
                pair_count += 1
                pair_diffs.append((lb["time"] - rb["time"]).total_seconds() * 1000.0)
                break
    if pair_diffs:
        stats = compute_stats(pair_diffs)
        print(f"  matched blocks: {pair_count}")
        print(f"  min: {stats['min']:.3f} ms, max: {stats['max']:.3f} ms, mean: {stats['mean']:.3f} ms")
        print(f"  median: {stats['median']:.3f} ms, p95: {stats['p95']:.3f} ms, p99: {stats['p99']:.3f} ms")
    else:
        print("  No matching left/right simulator blocks at the same timestamp")

    return 0


def parse_datetime_arg(arg):
    """Parse user-supplied datetime or date."""
    if not arg:
        return None
    formats = [
        "%Y-%m-%d %H:%M:%S.%f",
        "%Y-%m-%d %H:%M:%S",
        "%Y-%m-%d %H:%M",
        "%Y-%m-%d",
        "%Y-%m-%dT%H:%M:%S.%f",
        "%Y-%m-%dT%H:%M:%S",
    ]
    for fmt in formats:
        try:
            return datetime.strptime(arg, fmt)
        except ValueError:
            continue
    raise argparse.ArgumentTypeError(f"Cannot parse datetime: {arg}")


def main():
    parser = argparse.ArgumentParser(
        description="Correlate Kuavo leg events with DamiaoSimulator motor events and measure delay."
    )
    parser.add_argument(
        "--log-dir",
        default=DEFAULT_LOG_DIR,
        help=f"Directory containing kuavo*.log, left*.log, right*.log (default: {DEFAULT_LOG_DIR})",
    )
    parser.add_argument(
        "--from",
        dest="start",
        type=parse_datetime_arg,
        help="Start datetime (e.g. '2026-08-08 02:18:46')",
    )
    parser.add_argument(
        "--to",
        dest="end",
        type=parse_datetime_arg,
        help="End datetime (e.g. '2026-08-08 02:30:00')",
    )
    parser.add_argument(
        "--window-ms",
        type=int,
        default=100,
        help="Maximum matching window in milliseconds (default: 100)",
    )
    args = parser.parse_args()

    return analyze(args.log_dir, args.start, args.end, args.window_ms)


if __name__ == "__main__":
    sys.exit(main())
