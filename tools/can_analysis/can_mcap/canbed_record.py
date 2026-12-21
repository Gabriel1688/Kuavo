"""Binary record format of the CANBed probe firmware.

The layout is defined in tools/canbed_probe/record.h; this module is its
host-side twin. 24-byte little-endian records with a sync byte and a CRC-8,
so a stream can be resynchronised after a corrupted or truncated USB packet.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Iterator

SYNC = 0xAA
TYPE_FRAME = 1
TYPE_STATUS = 2
FLAG_EXT = 0x80
FLAG_RTR = 0x40
DLC_MASK = 0x0F
RECORD_SIZE = 24
PROTOCOL_VERSION = 1

_HDR = struct.Struct("<BBBBIII8s")  # sync type flags crc counter micros id data
_STATUS = struct.Struct("<HHBBBB")  # rx_overflow host_drop eflg rec tec mode
assert _HDR.size == RECORD_SIZE


def crc8(data: bytes, crc: int = 0) -> int:
    """CRC-8, polynomial 0x07, init 0, no reflection, as record.h computes it."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def record_crc(raw: bytes) -> int:
    return crc8(raw[4:RECORD_SIZE], crc8(raw[0:3]))


@dataclass(frozen=True)
class FrameRecord:
    counter: int
    micros: int
    can_id: int
    dlc: int
    data: bytes  # exactly dlc bytes
    extended: bool = False
    remote: bool = False


@dataclass(frozen=True)
class StatusRecord:
    counter: int
    micros: int
    rx_overflow: int
    host_drop: int
    eflg: int
    rx_err_count: int
    tx_err_count: int
    mode: int


Record = FrameRecord | StatusRecord


def encode(rec: Record) -> bytes:
    if isinstance(rec, FrameRecord):
        if not 0 <= rec.dlc <= 8 or len(rec.data) != rec.dlc:
            raise ValueError("dlc must be 0..8 and match the data length")
        flags = rec.dlc | (FLAG_EXT if rec.extended else 0) | (FLAG_RTR if rec.remote else 0)
        body = _HDR.pack(SYNC, TYPE_FRAME, flags, 0, rec.counter & 0xFFFFFFFF, rec.micros & 0xFFFFFFFF, rec.can_id, rec.data.ljust(8, b"\0"))
    else:
        payload = _STATUS.pack(rec.rx_overflow & 0xFFFF, rec.host_drop & 0xFFFF, rec.eflg & 0xFF, rec.rx_err_count & 0xFF, rec.tx_err_count & 0xFF, rec.mode & 0xFF)
        body = _HDR.pack(SYNC, TYPE_STATUS, 0, 0, rec.counter & 0xFFFFFFFF, rec.micros & 0xFFFFFFFF, 0, payload)
    raw = bytearray(body)
    raw[3] = record_crc(bytes(raw))
    return bytes(raw)


def decode(raw: bytes) -> Record | None:
    """Decode one 24-byte record. None if the sync, CRC or type is wrong."""
    if len(raw) != RECORD_SIZE or raw[0] != SYNC or raw[3] != record_crc(raw):
        return None
    _, rtype, flags, _, counter, micros, can_id, data = _HDR.unpack(raw)
    if rtype == TYPE_FRAME:
        dlc = flags & DLC_MASK
        if dlc > 8:
            return None
        return FrameRecord(counter, micros, can_id, dlc, data[:dlc], bool(flags & FLAG_EXT), bool(flags & FLAG_RTR))
    if rtype == TYPE_STATUS:
        return StatusRecord(counter, micros, *_STATUS.unpack(data))
    return None


@dataclass
class StreamStats:
    records: int = 0
    crc_failures: int = 0
    resyncs: int = 0  # times the parser skipped bytes to find the next record
    skipped_bytes: int = 0


class RecordParser:
    """Incremental parser: feed() bytes in any chunking, get whole records out."""

    def __init__(self, stats: StreamStats | None = None) -> None:
        self.buf = bytearray()
        self.stats = stats if stats is not None else StreamStats()

    def feed(self, chunk: bytes) -> Iterator[Record]:
        self.buf += chunk
        while len(self.buf) >= RECORD_SIZE:
            if self.buf[0] != SYNC:
                self._skip_to_next_sync()
                continue
            raw = bytes(self.buf[:RECORD_SIZE])
            rec = decode(raw)
            if rec is None:
                self.stats.crc_failures += 1
                self._skip_to_next_sync()
                continue
            del self.buf[:RECORD_SIZE]
            self.stats.records += 1
            yield rec

    def _skip_to_next_sync(self) -> None:
        nxt = self.buf.find(bytes([SYNC]), 1)
        n = nxt if nxt > 0 else len(self.buf)
        del self.buf[:n]
        self.stats.skipped_bytes += n
        self.stats.resyncs += 1


def iter_records(data: bytes, stats: StreamStats | None = None) -> Iterator[Record]:
    """Parse a whole recorded stream."""
    yield from RecordParser(stats).feed(data)
