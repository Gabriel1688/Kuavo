"""Turn the analyser's millisecond time of day into nanosecond timestamps.

Rules (design D4): the date comes from the caller (flag or file mtime); a
backward step in time of day adds one day; frames that share a millisecond
are spread inside it in serial-number order, the k-th of n at
t_ms + k * 1 ms / n, so order is kept and nothing leaves the millisecond.
"""

from __future__ import annotations

import datetime as _dt
import os
from typing import Iterable, Sequence

from .reader import Frame

NS_PER_MS = 1_000_000
MS_PER_DAY = 24 * 60 * 60 * 1000


def date_for_file(path: str, date_flag: str | None) -> _dt.date:
    if date_flag:
        return _dt.date.fromisoformat(date_flag)
    return _dt.datetime.fromtimestamp(os.path.getmtime(path), tz=_dt.timezone.utc).date()


def midnight_ns(date: _dt.date) -> int:
    midnight = _dt.datetime(date.year, date.month, date.day, tzinfo=_dt.timezone.utc)
    return int(midnight.timestamp()) * 1_000_000_000


def assign_times(frames: Sequence[Frame], date: _dt.date) -> list[tuple[int, Frame]]:
    """Return (log_time_ns, frame) pairs in input order. Input must be one file's frames in serial-number order."""
    base = midnight_ns(date)
    out: list[tuple[int, Frame]] = []
    day_offset_ms = 0
    prev_ms: int | None = None
    i = 0
    n_total = len(frames)
    while i < n_total:
        t_ms = frames[i].t_of_day_ms
        if prev_ms is not None and t_ms < prev_ms:
            day_offset_ms += MS_PER_DAY  # crossed midnight
        prev_ms = t_ms
        j = i
        while j < n_total and frames[j].t_of_day_ms == t_ms:
            j += 1
        n = j - i
        ms_ns = base + (t_ms + day_offset_ms) * NS_PER_MS
        for k in range(n):
            out.append((ms_ns + (k * NS_PER_MS) // n, frames[i + k]))
        i = j
    return out


def merge_by_time(streams: Iterable[list[tuple[int, Frame]]]) -> list[tuple[int, Frame]]:
    """Merge already-ordered per-file streams into one non-decreasing sequence. Ties keep bus order then serial number."""
    merged: list[tuple[int, Frame]] = []
    for s in streams:
        merged.extend(s)
    merged.sort(key=lambda p: (p[0], p[1].bus, p[1].sn))
    return merged
