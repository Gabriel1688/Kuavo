"""Spec scenarios for canbed-probe-capture (host side). Run: .venv/bin/python -m unittest discover -s tools/can_analysis -p 'test_*.py'"""

from __future__ import annotations

import csv
import datetime as dt
import json
import os
import struct
import tempfile
import unittest
from pathlib import Path

from can_mcap import canbed_log as cl
from can_mcap import canbed_record as cr
from can_mcap.reader import ReadStats, read_frames

HERE = Path(__file__).resolve().parent
FIX = HERE / "fixtures"
T0 = dt.datetime(2026, 12, 21, 0, 14, 15, 651000)


def build_fixture_stream() -> bytes:
    """Deterministic probe stream: 10 IMU cycles (0x515..0x517) from the real
    analyser sample, 250 Hz, counters from 100 with counter 115 missing, the
    microsecond clock crossing the 32-bit wrap, one status record with one
    controller overflow after the 20th frame."""
    rows = [r for r in csv.reader(open(FIX / "imu.csv", encoding="gbk"))][1:]
    payloads = [(int(r[5], 16), bytes.fromhex(r[8].replace(" ", ""))) for r in rows]
    out = bytearray()
    counter, micros = 100, 0xFFFFF000  # wraps after 4096 us, inside the second cycle
    for cycle in range(10):
        for k in range(3):
            can_id, data = payloads[(cycle * 3 + k) % len(payloads)]
            can_id = 0x515 + k
            if counter == 115:
                counter += 1  # the lost frame
            out += cr.encode(cr.FrameRecord(counter, micros & 0xFFFFFFFF, can_id, 8, data))
            counter += 1
            micros += 50
            if counter == 121:
                out += cr.encode(cr.StatusRecord(1, micros & 0xFFFFFFFF, rx_overflow=1, host_drop=0, eflg=0x40, rx_err_count=0, tx_err_count=0, mode=1))
        micros += 4000 - 150
    return bytes(out)


class Codec(unittest.TestCase):
    def test_round_trip_and_size(self):
        r = cr.FrameRecord(7, 123456, 0x515, 8, bytes(range(8)))
        raw = cr.encode(r)
        self.assertEqual(len(raw), 24)
        self.assertEqual(cr.decode(raw), r)
        s = cr.StatusRecord(3, 99, 5, 2, 0xC0, 1, 0, 1)
        self.assertEqual(cr.decode(cr.encode(s)), s)

    def test_extended_and_remote_flags(self):
        r = cr.FrameRecord(1, 0, 0x1ABCDEF0, 0, b"", extended=True, remote=True)
        self.assertEqual(cr.decode(cr.encode(r)), r)

    def test_corrupt_record_is_skipped_and_stream_resyncs(self):
        recs = [cr.FrameRecord(i, i * 10, 0x515, 2, bytes([i & 0xFF, 1])) for i in range(5)]
        raw = bytearray(b"".join(cr.encode(r) for r in recs))
        raw[2 * 24 + 20] ^= 0xFF  # a data byte of record 2
        st = cr.StreamStats()
        got = list(cr.iter_records(b"\x00\x11" + bytes(raw), st))  # leading junk too
        self.assertEqual([g.counter for g in got], [0, 1, 3, 4])
        self.assertEqual(st.crc_failures, 1)
        self.assertGreaterEqual(st.resyncs, 2)

    def test_chunking_does_not_matter(self):
        raw = b"".join(cr.encode(cr.FrameRecord(i, i, 1, 1, b"\x01")) for i in range(50))
        p = cr.RecordParser()
        got = []
        for i in range(0, len(raw), 7):
            got.extend(p.feed(raw[i : i + 7]))
        self.assertEqual(len(got), 50)


class Handshake(unittest.TestCase):
    def test_parse(self):
        hs = cl.parse_handshake("CANBED-PROBE 1 bus=imu bitrate=1000000 crystal=16000000\r\n")
        self.assertEqual((hs.version, hs.bus, hs.bitrate, hs.crystal), (1, "imu", 1000000, 16000000))
        self.assertIsNone(cl.parse_handshake("garbage"))

    def test_ports_map_by_label_not_order(self):
        """Two probes enumerate in either order; frames land in the file named by the handshake label."""
        class FakeProbe:
            def __init__(self, label, payload):
                self.port, self.label, self.payload, self.sent = f"/dev/fake-{label}", label, payload, False
            def handshake(self):
                return cl.parse_handshake(f"CANBED-PROBE 1 bus={self.label} bitrate=1000000 crystal=16000000")
            def start(self):
                pass
            def read(self):
                if self.sent:
                    return b""
                self.sent = True
                return self.payload
            def stop(self):
                pass

        motor = b"".join(cr.encode(cr.FrameRecord(i, i * 100, 0x01, 8, bytes(8))) for i in range(3))
        imu = b"".join(cr.encode(cr.FrameRecord(i, i * 100, 0x515, 8, bytes(8))) for i in range(2))
        for order in ((("imu", imu), ("motor", motor)), (("motor", motor), ("imu", imu))):
            with tempfile.TemporaryDirectory() as d:
                probes = [FakeProbe(l, p) for l, p in order]
                real = cl.SerialProbe
                try:
                    it = iter(probes)
                    cl.SerialProbe = lambda port: next(it)  # noqa: E731
                    import threading
                    stop = threading.Event()
                    threading.Timer(0.3, stop.set).start()
                    summaries = cl.run_live([p.port for p in probes], Path(d), T0, False, stop, log=lambda *_: None)
                finally:
                    cl.SerialProbe = real
                by_bus = {s.bus: s for s in summaries}
                self.assertEqual(by_bus["motor"].frames, 3)
                self.assertEqual(by_bus["imu"].frames, 2)
                rows = list(csv.reader(open(Path(d) / "imu.csv")))[1:]
                self.assertTrue(all(r[5] == "0X515" for r in rows))

    def test_duplicate_label_refused(self):
        class P:
            port = "x"
            def handshake(self):
                return cl.parse_handshake("CANBED-PROBE 1 bus=imu bitrate=1000000 crystal=16000000")
            def start(self): pass
            def read(self): return b""
            def stop(self): pass
        real = cl.SerialProbe
        try:
            cl.SerialProbe = lambda port: P()  # noqa: E731
            import threading
            with tempfile.TemporaryDirectory() as d:
                with self.assertRaises(RuntimeError):
                    cl.run_live(["a", "b"], Path(d), T0, False, threading.Event(), log=lambda *_: None)
        finally:
            cl.SerialProbe = real


class Timebase(unittest.TestCase):
    def test_first_frame_pairs_and_later_frames_follow_probe_clock(self):
        clk = cl.ProbeClock(T0)
        self.assertEqual(clk.wall_time(1000, dt.datetime(2030, 1, 1)), T0)  # host 'now' ignored when --start given
        self.assertEqual(clk.wall_time(1000 + 2_500_000, dt.datetime(2030, 1, 1)), T0 + dt.timedelta(seconds=2.5))

    def test_32bit_wrap_is_unwrapped(self):
        clk = cl.ProbeClock(T0)
        clk.wall_time(0xFFFFFF00, T0)
        t = clk.wall_time(0x00000100, T0)
        self.assertEqual(t, T0 + dt.timedelta(microseconds=0x200))

    def test_format_has_six_fraction_digits(self):
        self.assertEqual(cl.format_time_of_day(dt.datetime(2026, 1, 1, 0, 14, 15, 651007)), "00:14:15.651007")


class Replay(unittest.TestCase):
    def test_fixture_is_reproducible(self):
        self.assertEqual((FIX / "canbed_imu.bin").read_bytes(), build_fixture_stream())

    def test_replay_matches_expected_csv_and_sidecar(self):
        with tempfile.TemporaryDirectory() as d:
            s = cl.run_replay(FIX / "canbed_imu.bin", "imu", Path(d), T0)
            got = (Path(d) / "imu.csv").read_text(encoding="utf-8")
            self.assertEqual(got, (FIX / "canbed_imu.expected.csv").read_text(encoding="utf-8"))
            side = json.loads((Path(d) / "imu.summary.json").read_text())
        self.assertEqual((s.frames, s.counter_gaps, s.frames_lost), (30, 1, 1))
        self.assertEqual((s.counter_first, s.counter_last), (100, 130))
        self.assertEqual((s.status_records, s.rx_overflow, s.eflg_last), (1, 1, 0x40))
        self.assertEqual(s.crc_failures, 0)
        self.assertEqual(side["clock_offset_us"], s.clock_offset_us)
        self.assertIn("start_wall", side)

    def test_csv_columns_match_the_analyser(self):
        rows = list(csv.reader(open(FIX / "canbed_imu.expected.csv", encoding="utf-8")))
        self.assertEqual(rows[0], cl.CSV_HEADER)
        r = rows[1]
        self.assertEqual(len(r), 9)
        self.assertEqual(r[0], "100")
        self.assertRegex(r[1], r"^\d\d:\d\d:\d\d\.\d{6}$")
        self.assertEqual(r[1], "00:14:15.651000")
        self.assertEqual((r[2], r[3], r[4], r[5], r[6], r[7]), ("data frame", "standard frame", "CAN", "0X515", "receive", "8"))
        self.assertRegex(r[8], r"^([0-9a-f]{2} ){7}[0-9a-f]{2}$")
        sn = [int(x[0]) for x in rows[1:]]
        self.assertNotIn(115, sn)
        self.assertEqual(len(sn), 30)

    def test_converter_reads_the_file_without_skips(self):
        st = ReadStats()
        frames = list(read_frames(str(FIX / "canbed_imu.expected.csv"), "imu", st))
        self.assertEqual((st.rows, st.skipped), (30, 0))
        self.assertEqual(frames[0].sn, 100)
        self.assertEqual(frames[0].can_id, 0x515)
        self.assertEqual(frames[0].t_of_day_ms, (14 * 60 + 15) * 1000 + 651)

    def test_time_is_monotonic_across_the_wrap(self):
        rows = list(csv.reader(open(FIX / "canbed_imu.expected.csv", encoding="utf-8")))[1:]
        times = [r[1] for r in rows]
        self.assertEqual(times, sorted(times))
        self.assertEqual(times[-1], "00:14:15.687100")  # 9 cycle gaps of 4 ms + 2 frames of 50 us


if __name__ == "__main__":
    unittest.main()
