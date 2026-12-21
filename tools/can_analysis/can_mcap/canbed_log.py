"""Host logger for CANBed RP2040 probes.

Reads the binary record stream of one probe per bus (tools/canbed_probe) and
writes, per bus, the bus-analyser's nine-column CSV with microsecond time of
day plus a sidecar summary. All probes in one session take their time of day
from this host's clock, paired with each probe's microsecond counter at its
first frame, so the converter (python -m can_mcap) merges the files without
an offset.

    python -m can_mcap.canbed_log --port /dev/ttyACM0 --port /dev/ttyACM1 --out-dir captures/
    python -m can_mcap.canbed_log --replay stream.bin --bus imu --start 2026-12-21T00:14:15 --out-dir out/
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import re
import signal
import statistics
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import BinaryIO, Iterable

from . import canbed_record as cr

CSV_HEADER = ["s/n", "timestamp", "frame type", "frame format", "CAN type", "ID", "status", "length", "content"]
HANDSHAKE_RE = re.compile(r"^CANBED-PROBE\s+(\d+)\s+(.*)$")
VALID_LABELS = ("motor", "imu")


@dataclass(frozen=True)
class Handshake:
    version: int
    bus: str
    bitrate: int
    crystal: int
    raw: str


def parse_handshake(line: str) -> Handshake | None:
    m = HANDSHAKE_RE.match(line.strip())
    if not m:
        return None
    kv = dict(p.split("=", 1) for p in m.group(2).split() if "=" in p)
    try:
        return Handshake(int(m.group(1)), kv.get("bus", ""), int(kv.get("bitrate", "0")), int(kv.get("crystal", "0")), line.strip())
    except ValueError:
        return None


# --- time pairing -----------------------------------------------------------


class ProbeClock:
    """Pairs the host wall clock with the probe's 32-bit microsecond counter."""

    def __init__(self, t0_wall: dt.datetime | None = None) -> None:
        self.t0_wall_override = t0_wall
        self.t0_wall: dt.datetime | None = None
        self.micros_first: int | None = None
        self._last_raw: int | None = None
        self._wraps = 0

    def unwrap(self, raw: int) -> int:
        if self._last_raw is not None and raw < self._last_raw and self._last_raw - raw > 0x80000000:
            self._wraps += 1
        self._last_raw = raw
        return raw + (self._wraps << 32)

    def wall_time(self, raw_micros: int, host_now: dt.datetime) -> dt.datetime:
        us = self.unwrap(raw_micros)
        if self.t0_wall is None:
            self.t0_wall = self.t0_wall_override or host_now
            self.micros_first = us
        return self.t0_wall + dt.timedelta(microseconds=us - self.micros_first)

    @property
    def offset_us(self) -> int | None:
        if self.t0_wall is None:
            return None
        epoch_us = int(self.t0_wall.replace(tzinfo=None).timestamp() * 1_000_000)
        return epoch_us - self.micros_first


def format_time_of_day(t: dt.datetime) -> str:
    return f"{t.hour:02d}:{t.minute:02d}:{t.second:02d}.{t.microsecond:06d}"


# --- per-bus writer ---------------------------------------------------------


@dataclass
class BusSummary:
    bus: str
    source: str
    handshake: str = ""
    start_wall: str = ""
    stop_wall: str = ""
    frames: int = 0
    status_records: int = 0
    counter_first: int | None = None
    counter_last: int | None = None
    counter_gaps: int = 0
    frames_lost: int = 0
    rx_overflow: int = 0
    host_drop: int = 0
    eflg_last: int = 0
    rx_err_count_last: int = 0
    tx_err_count_last: int = 0
    crc_failures: int = 0
    resyncs: int = 0
    skipped_bytes: int = 0
    clock_offset_us: int | None = None
    host_lag_us: dict = field(default_factory=dict)


class BusWriter:
    """Writes one bus's CSV and sidecar from decoded probe records."""

    LAG_SAMPLE_EVERY = 16

    def __init__(self, bus: str, out_dir: Path, source: str, t0_wall: dt.datetime | None = None, raw_copy: BinaryIO | None = None) -> None:
        if bus not in VALID_LABELS:
            raise ValueError(f"unknown bus label {bus!r}; expected one of {VALID_LABELS}")
        self.bus = bus
        self.csv_path = out_dir / f"{bus}.csv"
        self.summary_path = out_dir / f"{bus}.summary.json"
        self._fh = open(self.csv_path, "w", encoding="utf-8", newline="")
        self._csv = csv.writer(self._fh, quoting=csv.QUOTE_ALL, lineterminator="\n")
        self._csv.writerow(CSV_HEADER)
        self.clock = ProbeClock(t0_wall)
        self.summary = BusSummary(bus=bus, source=source)
        self.stats = cr.StreamStats()
        self.parser = cr.RecordParser(self.stats)
        self._lags: list[int] = []
        self._raw_copy = raw_copy

    def feed_bytes(self, chunk: bytes, host_now: dt.datetime | None = None) -> None:
        if self._raw_copy is not None:
            self._raw_copy.write(chunk)
        now = host_now or dt.datetime.now()
        for rec in self.parser.feed(chunk):
            self.feed_record(rec, now)

    def feed_record(self, rec: cr.Record, host_now: dt.datetime) -> None:
        s = self.summary
        if isinstance(rec, cr.FrameRecord):
            t = self.clock.wall_time(rec.micros, host_now)
            if s.frames == 0:
                s.start_wall = t.isoformat(timespec="microseconds")
                s.counter_first = rec.counter
            elif s.counter_last is not None:
                gap = (rec.counter - s.counter_last - 1) & 0xFFFFFFFF
                if gap:
                    s.counter_gaps += 1
                    s.frames_lost += gap
            s.counter_last = rec.counter
            s.frames += 1
            s.stop_wall = t.isoformat(timespec="microseconds")
            if s.frames % self.LAG_SAMPLE_EVERY == 1:
                self._lags.append(int((host_now - t).total_seconds() * 1_000_000))
            id_width = 8 if rec.extended else 3
            self._csv.writerow([
                str(rec.counter),
                format_time_of_day(t),
                "remote frame" if rec.remote else "data frame",
                "extended frame" if rec.extended else "standard frame",
                "CAN",
                f"0X{rec.can_id:0{id_width}X}",
                "receive",
                str(rec.dlc),
                " ".join(f"{b:02x}" for b in rec.data),
            ])
        else:
            s.status_records += 1
            s.rx_overflow = rec.rx_overflow
            s.host_drop = rec.host_drop
            s.eflg_last = rec.eflg
            s.rx_err_count_last = rec.rx_err_count
            s.tx_err_count_last = rec.tx_err_count

    def close(self) -> BusSummary:
        s = self.summary
        s.crc_failures = self.stats.crc_failures
        s.resyncs = self.stats.resyncs
        s.skipped_bytes = self.stats.skipped_bytes
        s.clock_offset_us = self.clock.offset_us
        if self._lags:
            s.host_lag_us = {"min": min(self._lags), "median": int(statistics.median(self._lags)), "max": max(self._lags), "samples": len(self._lags)}
        self._fh.flush()
        self._fh.close()
        if self._raw_copy is not None:
            self._raw_copy.close()
        self.summary_path.write_text(json.dumps(s.__dict__, indent=2) + "\n", encoding="utf-8")
        return s


# --- sources ----------------------------------------------------------------


class SerialProbe:
    """A probe on a serial port: handshake, start/stop streaming, read chunks."""

    def __init__(self, port: str, timeout: float = 0.05) -> None:
        import serial  # pyserial, imported here so replay works without it

        self.port = port
        self.ser = serial.Serial(port, 115200, timeout=timeout)

    def handshake(self, attempts: int = 3, wait: float = 1.0) -> Handshake:
        self.ser.write(b"X\n")  # stop a stream left over from an earlier session
        self.ser.flush()
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        for _ in range(attempts):
            self.ser.write(b"?\n")
            self.ser.flush()
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                line = self.ser.readline()
                if not line:
                    continue
                hs = parse_handshake(line.decode("ascii", errors="replace"))
                if hs:
                    return hs
        raise RuntimeError(f"{self.port}: no CANBED-PROBE handshake")

    def start(self) -> None:
        self.ser.reset_input_buffer()
        self.ser.write(b"S\n")
        self.ser.flush()

    def read(self) -> bytes:
        n = self.ser.in_waiting
        return self.ser.read(n if n else 1)

    def stop(self) -> None:
        try:
            self.ser.write(b"X\n")
            self.ser.flush()
        finally:
            self.ser.close()


def pump(read: callable, writer: BusWriter, stop: threading.Event) -> None:
    while not stop.is_set():
        chunk = read()
        if chunk:
            writer.feed_bytes(chunk)


# --- session ----------------------------------------------------------------


def run_live(ports: Iterable[str], out_dir: Path, t0_wall: dt.datetime | None, record_raw: bool, stop: threading.Event, log=print) -> list[BusSummary]:
    probes: list[tuple[SerialProbe, Handshake]] = []
    for port in ports:
        p = SerialProbe(port)
        hs = p.handshake()
        if hs.version != cr.PROTOCOL_VERSION:
            raise RuntimeError(f"{port}: protocol version {hs.version}, this logger speaks {cr.PROTOCOL_VERSION}")
        if hs.bus in [h.bus for _, h in probes]:
            raise RuntimeError(f"{port}: bus label {hs.bus!r} already claimed by another probe")
        probes.append((p, hs))
        log(f"{port}: {hs.raw}")
    writers: list[BusWriter] = []
    threads: list[threading.Thread] = []
    for p, hs in probes:
        raw = open(out_dir / f"{hs.bus}.bin", "wb") if record_raw else None
        w = BusWriter(hs.bus, out_dir, p.port, t0_wall, raw)
        w.summary.handshake = hs.raw
        writers.append(w)
    for p, _ in probes:
        p.start()
    for (p, _), w in zip(probes, writers):
        t = threading.Thread(target=pump, args=(p.read, w, stop), name=f"pump-{w.bus}", daemon=True)
        t.start()
        threads.append(t)
    log(f"logging {', '.join(w.bus for w in writers)} to {out_dir}; Ctrl-C to stop")
    try:
        while not stop.is_set():
            stop.wait(0.5)
    finally:
        stop.set()
        for t in threads:
            t.join(timeout=2.0)
        for p, _ in probes:
            p.stop()
    return [w.close() for w in writers]


def run_replay(path: Path, bus: str, out_dir: Path, t0_wall: dt.datetime | None, chunk_size: int = 4096) -> BusSummary:
    w = BusWriter(bus, out_dir, f"replay:{path}", t0_wall)
    w.summary.handshake = "replay"
    host_now = t0_wall or dt.datetime.now()
    with open(path, "rb") as fh:
        while True:
            chunk = fh.read(chunk_size)
            if not chunk:
                break
            w.feed_bytes(chunk, host_now)
    return w.close()


def _parse_start(text: str | None) -> dt.datetime | None:
    return dt.datetime.fromisoformat(text) if text else None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m can_mcap.canbed_log", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", action="append", default=[], help="serial port of a probe; repeat for the second bus")
    ap.add_argument("--replay", type=Path, help="recorded binary stream to replay instead of a port")
    ap.add_argument("--bus", choices=VALID_LABELS, help="bus label for --replay (live probes report their own)")
    ap.add_argument("--out-dir", type=Path, default=Path("."), help="where <bus>.csv and <bus>.summary.json go")
    ap.add_argument("--start", help="wall time of the first frame as ISO 8601 (default: now; use for replay)")
    ap.add_argument("--record-raw", action="store_true", help="also save each probe's binary stream as <bus>.bin for later replay")
    a = ap.parse_args(argv)

    a.out_dir.mkdir(parents=True, exist_ok=True)
    t0 = _parse_start(a.start)
    if a.replay:
        if not a.bus:
            ap.error("--replay needs --bus")
        s = run_replay(a.replay, a.bus, a.out_dir, t0)
        summaries = [s]
    elif a.port:
        stop = threading.Event()
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        summaries = run_live(a.port, a.out_dir, t0, a.record_raw, stop)
    else:
        ap.error("give --port (one per probe) or --replay FILE --bus LABEL")
        return 2
    for s in summaries:
        print(f"{s.bus}: {s.frames} frames, {s.counter_gaps} gaps ({s.frames_lost} lost), {s.rx_overflow} controller overflows, {s.host_drop} host drops, {s.crc_failures} crc failures -> {a.out_dir / (s.bus + '.csv')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
