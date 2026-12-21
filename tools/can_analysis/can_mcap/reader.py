"""Read a bus-analyser CSV export into frames.

Column order of the export (header text is ignored, it is often mojibake):
  0 serial number, 1 time of day HH:MM:SS.mmm, 2 frame type, 3 frame format,
  4 CAN type, 5 ID like "0X515", 6 status, 7 DLC, 8 payload as hex bytes.
The same layout is parsed by tools/imuSimulator.cpp for its replay mode.
"""

from __future__ import annotations

import csv
import io
from dataclasses import dataclass
from typing import Iterator, Sequence

ENCODINGS = ("gbk", "utf-8")


@dataclass(frozen=True)
class Frame:
    bus: str
    sn: int
    t_of_day_ms: int  # milliseconds since midnight, analyser clock
    can_id: int
    dlc: int
    data: bytes
    frame_format: str = ""  # analyser's own wording, kept for /can/raw


@dataclass
class ReadStats:
    rows: int = 0
    skipped: int = 0
    encoding: str = ""
    warnings: list[str] | None = None

    def warn(self, msg: str) -> None:
        if self.warnings is None:
            self.warnings = []
        self.warnings.append(msg)


def _decode_bytes(raw: bytes, stats: ReadStats) -> str:
    for enc in ENCODINGS:
        try:
            text = raw.decode(enc)
            stats.encoding = enc
            return text
        except UnicodeDecodeError:
            continue
    stats.encoding = "latin-1"
    stats.warn("file is neither GBK nor utf-8; decoded as latin-1 (header text may be wrong, data fields are ASCII)")
    return raw.decode("latin-1")


def parse_time_of_day(text: str) -> int:
    """'HH:MM:SS.mmm' -> milliseconds since midnight. Fractions shorter or longer than 3 digits are accepted."""
    hms, _, frac = text.strip().partition(".")
    h, m, s = (int(p) for p in hms.split(":"))
    ms = int((frac + "000")[:3]) if frac else 0
    return ((h * 60 + m) * 60 + s) * 1000 + ms


def _parse_row(cols: Sequence[str], bus: str) -> Frame | None:
    if len(cols) < 9:
        return None
    try:
        sn = int(cols[0].strip())
        t_ms = parse_time_of_day(cols[1])
        can_id = int(cols[5].strip(), 16)
        dlc = int(cols[7].strip())
    except ValueError:
        return None
    if not 0 <= dlc <= 8:
        return None
    hexbytes = cols[8].split()
    if len(hexbytes) != dlc:
        return None
    try:
        data = bytes(int(b, 16) for b in hexbytes)
    except ValueError:
        return None
    return Frame(bus=bus, sn=sn, t_of_day_ms=t_ms, can_id=can_id, dlc=dlc, data=data, frame_format=cols[3].strip())


def read_frames(path: str, bus: str, stats: ReadStats | None = None) -> list[Frame]:
    """Parse one export. Rows that do not parse are counted in stats.skipped, never raised."""
    if stats is None:
        stats = ReadStats()
    with open(path, "rb") as fh:
        text = _decode_bytes(fh.read(), stats)
    frames: list[Frame] = []
    reader = csv.reader(io.StringIO(text))
    first = True
    for cols in reader:
        if first:
            first = False
            # The header row never parses as a frame; skip it without counting it.
            if _parse_row(cols, bus) is None:
                continue
        if not cols or all(not c.strip() for c in cols):
            continue
        stats.rows += 1
        frame = _parse_row(cols, bus)
        if frame is None:
            stats.skipped += 1
            continue
        frames.append(frame)
    return frames


def iter_frames(paths_by_bus: dict[str, str], stats_by_bus: dict[str, ReadStats]) -> Iterator[Frame]:
    for bus, path in paths_by_bus.items():
        stats = stats_by_bus.setdefault(bus, ReadStats())
        yield from read_frames(path, bus, stats)
