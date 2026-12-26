"""Spec scenarios for can-capture-to-mcap. Run: .venv/bin/python -m unittest discover -s tools/can_analysis -p 'test_*.py'"""

from __future__ import annotations

import datetime
import json
import os
import struct
import tempfile
import unittest
from pathlib import Path

from mcap.reader import make_reader

from can_mcap import decoders as d
from can_mcap.convert import Options, convert
from can_mcap.limits import MotorLimits, parse_config
from can_mcap.reader import ReadStats, read_frames
from can_mcap.timebase import assign_times

HERE = Path(__file__).resolve().parent
FIX = HERE / "fixtures"
CONFIG = HERE.parents[1] / "config" / "config.yaml"
LIM = MotorLimits(str(CONFIG)).for_id(1)


def _convert(**kw) -> tuple[dict, dict[str, list[dict]], list[int], object]:
    out = tempfile.NamedTemporaryFile(suffix=".mcap", delete=False)
    out.close()
    opt = Options(output=out.name, date="2026-12-21", config=str(CONFIG), **kw)
    summary = convert(opt)
    by_topic: dict[str, list[dict]] = {}
    times: list[int] = []
    with open(out.name, "rb") as fh:
        r = make_reader(fh)
        s = r.get_summary()
        for _, ch, m in r.iter_messages(log_time_order=True):
            by_topic.setdefault(ch.topic, []).append(json.loads(m.data))
            times.append(m.log_time)
        meta = list(r.iter_metadata())
    os.unlink(out.name)
    return summary, by_topic, times, (s, meta)


class Reader(unittest.TestCase):
    def test_header_ignored_and_gbk(self):
        st = ReadStats()
        frames = read_frames(str(FIX / "imu.csv"), "imu", st)
        self.assertEqual(len(frames), 21)
        self.assertEqual(st.skipped, 0)
        self.assertEqual(st.encoding, "gbk")

    def test_malformed_row_skipped_and_counted(self):
        text = (FIX / "imu.csv").read_bytes().decode("gbk")
        text += '"1","00:14:15.652","x","x","CAN","0X515","x","8","79 37 8b 3c"\n'  # DLC 8, 4 bytes
        text += '"2","00:14:15.652","x","x","CAN","0X515","x","zz","79 37 8b 3c e3 23 3b bc"\n'  # bad DLC
        with tempfile.NamedTemporaryFile("wb", suffix=".csv", delete=False) as fh:
            fh.write(text.encode("gbk"))
        st = ReadStats()
        frames = read_frames(fh.name, "imu", st)
        os.unlink(fh.name)
        self.assertEqual(len(frames), 21)
        self.assertEqual(st.rows, 23)
        self.assertEqual(st.skipped, 2)


class TimeBase(unittest.TestCase):
    def test_spread_within_millisecond(self):
        frames = read_frames(str(FIX / "imu.csv"), "imu")
        times = [t for t, _ in assign_times(frames, datetime.date(2026, 12, 21))]
        self.assertTrue(all(b > a for a, b in zip(times, times[1:])))
        self.assertLess(times[-1] - times[0], 1_000_000)
        self.assertEqual(times[0] % 1_000_000, 0)

    def test_midnight_wrap_adds_a_day(self):
        from can_mcap.reader import Frame
        f = [Frame("imu", 1, 86_399_999, 0x515, 8, bytes(8)), Frame("imu", 2, 5, 0x515, 8, bytes(8))]
        times = [t for t, _ in assign_times(f, datetime.date(2026, 12, 21))]
        self.assertGreater(times[1], times[0])
        self.assertEqual(times[1] - times[0], 6 * 1_000_000)


class Decoders(unittest.TestCase):
    def test_imu_sample_row(self):
        g0, g1 = d.decode_imu_pair(bytes.fromhex("79378b3ce3233bbc"))
        self.assertAlmostEqual(g0, 0.016994, places=6)
        self.assertAlmostEqual(g1, -0.011422, places=6)

    def test_imu_cycle_assembly(self):
        a = d.ImuAssembler()
        self.assertIsNone(a.feed(0x517, bytes(8)))  # trailing frame of a previous cycle: ignored
        self.assertIsNone(a.feed(0x515, struct.pack("<ff", 1, 2)))
        self.assertIsNone(a.feed(0x516, struct.pack("<ff", 3, 4)))
        s = a.feed(0x517, struct.pack("<ff", 5, 6))
        self.assertEqual((s.gyro, s.acc), ([1, 2, 3], [-4, -5, -6]))  # acc negated like ImuReader (gravity_vector)
        raw = d.ImuAssembler(acc_sign=1.0)
        raw.feed(0x515, struct.pack("<ff", 1, 2)); raw.feed(0x516, struct.pack("<ff", 3, 4))
        self.assertEqual(raw.feed(0x517, struct.pack("<ff", 5, 6)).acc, [4, 5, 6])

    def test_mit_round_trip(self):
        b = d.encode_mit(1.25, -3.0, 70, 4, 10, LIM)
        c = d.decode_command(b, LIM)
        self.assertEqual(c.kind, "mit")
        self.assertEqual(d.mit_integers(d.encode_mit(c.q, c.dq, c.kp, c.kd, c.tau, LIM)), d.mit_integers(b))
        self.assertAlmostEqual(c.dq, -3.0, places=9)
        self.assertAlmostEqual(c.kd, 4.0, places=9)

    def test_control_payloads(self):
        kinds = [d.decode_command(b"\xff" * 7 + bytes([x]), LIM).kind for x in (0xFC, 0xFD, 0xFE, 0xFB)]
        self.assertEqual(kinds, ["enable", "disable", "set_zero", "clear_error"])
        self.assertIsNone(d.decode_command(b"\xff" * 7 + b"\xfc", LIM).q)

    def test_feedback_status_and_id(self):
        fb = d.decode_feedback(0x13, d.encode_feedback(3, 0xB, 0.5, -1.0, 2.0, 40, 35, LIM), LIM)
        self.assertEqual((fb.motor_id, fb.status, fb.status_name, fb.t_mos, fb.t_rotor), (3, 0xB, "mos_overtemp", 40, 35))
        self.assertAlmostEqual(fb.dq, -1.0, places=9)

    def test_register_decode(self):
        rd = d.decode_param(bytes([3, 0, 0x33, 21]) + struct.pack("<f", 12.5))
        wr = d.decode_param(bytes([3, 0, 0x55, 7]) + struct.pack("<I", 0x13))
        self.assertEqual((rd.motor_id, rd.rid_name, rd.op, rd.value), (3, "PMAX", "read", 12.5))
        self.assertEqual((wr.rid_name, wr.op, wr.value), ("MST_ID", "write", 19))
        self.assertIsNone(d.decode_param(bytes([1, 0, 0x11, 0, 0, 0, 0, 0])))

    def test_limits_from_config_and_override(self):
        ml = MotorLimits(str(CONFIG))
        self.assertEqual({ml.for_id(i).type_name for i in range(1, 11)}, {"DM8009"})
        self.assertEqual((ml.for_id(1).p_max, ml.for_id(1).v_max, ml.for_id(1).t_max), (12.5, 45.0, 54.0))
        ml2 = MotorLimits(str(CONFIG), {3: "DM10010L"})
        self.assertEqual((ml2.for_id(3).v_max, ml2.for_id(3).t_max), (25.0, 200.0))
        types, ids = parse_config(CONFIG.read_text())
        self.assertEqual(sorted(ids), list(range(1, 11)))


class Conversion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.summary, cls.topics, cls.times, (cls.mcap_summary, cls.meta) = _convert(
            motor_csv=str(FIX / "motor.csv"), imu_csv=str(FIX / "imu.csv"))

    def test_merge_order(self):
        self.assertTrue(all(b >= a for a, b in zip(self.times, self.times[1:])))
        buses = [p["bus"] for p in self.topics["/can/raw"]]
        self.assertIn("imu", buses[20:30])
        self.assertIn("motor", buses[20:30])  # the two buses interleave inside the shared millisecond

    def test_raw_count_equals_parsed_rows(self):
        self.assertEqual(len(self.topics["/can/raw"]), 52 + 21)
        self.assertEqual(self.summary["skipped"], {"motor": 0, "imu": 0})

    def test_every_channel_has_a_schema(self):
        s = self.mcap_summary
        for ch in s.channels.values():
            self.assertEqual(ch.message_encoding, "json")
            self.assertEqual(s.schemas[ch.schema_id].encoding, "jsonschema")
            self.assertTrue(json.loads(s.schemas[ch.schema_id].data)["properties"])
        self.assertEqual({ci.compression for ci in s.chunk_indexes}, {"zstd"})

    def test_metadata_keys(self):
        md = self.meta[0].metadata
        for k in ("joint_map", "motor_limits", "sources", "capture_date", "converter_revision", "joints_rule"):
            self.assertIn(k, md)
        src = json.loads(md["sources"])
        self.assertEqual(src["motor"]["bitrate"], 1_000_000)
        self.assertEqual(src["imu"]["file"], "imu.csv")

    def test_decoded_channels(self):
        self.assertEqual(len(self.topics["/imu"]), 6)
        self.assertAlmostEqual(self.topics["/imu"][0]["gyro_x"], 0.016994, places=6)
        self.assertEqual([p["kind"] for p in self.topics["/motor/3/cmd"]], ["enable", "mit", "mit"])
        self.assertAlmostEqual(self.topics["/motor/3/cmd"][1]["q"], 0.3, places=3)
        self.assertEqual(self.topics["/motor/3/fb"][0]["status_name"], "enabled")
        self.assertEqual([p["rid_name"] for p in self.topics["/motor/params"]], ["PMAX", "MST_ID"])

    def test_joint_bursts(self):
        cmd = self.topics["/joints/cmd"]
        self.assertEqual(len(cmd), 2)
        self.assertEqual([round(v, 3) for v in cmd[1]["q"]], [round(0.1 * i + 0.5, 3) for i in range(1, 11)])
        state = self.topics["/joints/state"]
        self.assertEqual(state[0]["status"], [1] * 10)
        self.assertTrue(all(len(p["q"]) == 10 for p in cmd + state))

    def test_single_input(self):
        summary, topics, _, _ = _convert(imu_csv=str(FIX / "imu.csv"))
        self.assertEqual(set(topics), {"/can/raw", "/imu"})
        self.assertEqual(summary["rows"], {"imu": 21})


if __name__ == "__main__":
    unittest.main()
