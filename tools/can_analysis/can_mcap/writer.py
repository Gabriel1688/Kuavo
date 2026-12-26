"""MCAP output: JSON-encoded channels with JSON schemas, zstd chunks, metadata (design D1, D2, D7)."""

from __future__ import annotations

import json
from typing import Any

from mcap.writer import CompressionType, Writer

NUM_JOINTS = 10

_num = {"type": ["number", "null"]}
_int = {"type": "integer"}
_str = {"type": "string"}


def _schema(title: str, props: dict[str, Any], description: str) -> bytes:
    return json.dumps({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": title,
        "description": description,
        "type": "object",
        "properties": props,
    }).encode()


def _arr(item: dict[str, Any]) -> dict[str, Any]:
    return {"type": "array", "items": item, "minItems": NUM_JOINTS, "maxItems": NUM_JOINTS}


SCHEMAS: dict[str, bytes] = {
    "kuavo.Imu": _schema("kuavo.Imu", {
        "gyro_x": _num, "gyro_y": _num, "gyro_z": _num,
        "acc_x": _num, "acc_y": _num, "acc_z": _num,
    }, "One IMU cycle (0x515..0x517). gyro rad/s, acc g specific force (+1 on z upright; device gravity direction negated as in the reader). Layout: lib/imu/ImuReader.cpp."),
    "kuavo.MotorCmd": _schema("kuavo.MotorCmd", {
        "motor_id": _int, "kind": {"type": "string", "enum": ["mit", "enable", "disable", "set_zero", "clear_error", "unknown"]},
        "q": _num, "dq": _num, "kp": _num, "kd": _num, "tau": _num,
    }, "One command frame on CAN id 1..10. MIT fields in rad, rad/s, N*m/rad, N*m*s/rad, N*m. Layout: lib/motor/Motor.cpp setMitControl."),
    "kuavo.MotorFb": _schema("kuavo.MotorFb", {
        "motor_id": _int, "status": _int, "status_name": _str,
        "q": _num, "dq": _num, "tau": _num, "t_mos": _int, "t_rotor": _int,
    }, "One feedback frame on CAN id 0x11..0x1A. q rad, dq rad/s, tau N*m, temperatures deg C. Layout: lib/motor/Motor.cpp parseMotorStateData."),
    "kuavo.MotorParam": _schema("kuavo.MotorParam", {
        "motor_id": _int, "rid": _int, "rid_name": _str, "op": {"type": "string", "enum": ["read", "write"]}, "value": {"type": "number"},
    }, "Register read/write on CAN id 0x7FF (byte 2 = 0x33 read, 0x55 write). Layout: lib/motor/Motor.cpp parseMotorParamData."),
    "kuavo.CanRaw": _schema("kuavo.CanRaw", {
        "bus": _str, "sn": _int, "can_id": _int, "dlc": _int, "data": _str, "frame_format": _str, "time_of_day": _str,
    }, "Every parsed input row, undecoded. data is space-separated hex bytes; time_of_day is the analyser's HH:MM:SS.mmm."),
    "kuavo.JointsCmd": _schema("kuavo.JointsCmd", {
        "burst_index": _int, "q": _arr(_num), "dq": _arr(_num), "kp": _arr(_num), "kd": _arr(_num), "tau": _arr(_num),
    }, "Commands of one burst grouped by joint index 0..9 (motor id 1..10). null where the motor did not appear. Rule in metadata joints_rule."),
    "kuavo.JointsState": _schema("kuavo.JointsState", {
        "burst_index": _int, "q": _arr(_num), "dq": _arr(_num), "tau": _arr(_num),
        "status": _arr({"type": ["integer", "null"]}), "t_mos": _arr({"type": ["integer", "null"]}), "t_rotor": _arr({"type": ["integer", "null"]}),
    }, "First feedback per joint after one command burst, joint index 0..9 (motor id 1..10). null where none arrived before the next burst."),
}


class McapOut:
    def __init__(self, path: str, chunk_size: int = 1024 * 1024):
        self._fh = open(path, "wb")
        self._w = Writer(self._fh, chunk_size=chunk_size, compression=CompressionType.ZSTD)
        self._w.start(profile="", library="kuavo can_mcap")
        self._schema_ids: dict[str, int] = {}
        self._channels: dict[str, int] = {}
        self._seq: dict[int, int] = {}
        self.counts: dict[str, int] = {}

    def _schema_id(self, name: str) -> int:
        if name not in self._schema_ids:
            self._schema_ids[name] = self._w.register_schema(name=name, encoding="jsonschema", data=SCHEMAS[name])
        return self._schema_ids[name]

    def channel(self, topic: str, schema: str) -> int:
        if topic not in self._channels:
            self._channels[topic] = self._w.register_channel(topic=topic, message_encoding="json", schema_id=self._schema_id(schema))
            self.counts[topic] = 0
        return self._channels[topic]

    def write(self, topic: str, schema: str, log_time_ns: int, payload: dict[str, Any]) -> None:
        cid = self.channel(topic, schema)
        seq = self._seq.get(cid, 0)
        self._w.add_message(channel_id=cid, log_time=log_time_ns, publish_time=log_time_ns, sequence=seq,
                            data=json.dumps(payload, separators=(",", ":"), allow_nan=False).encode())
        self._seq[cid] = seq + 1
        self.counts[topic] += 1

    def metadata(self, name: str, data: dict[str, Any]) -> None:
        self._w.add_metadata(name, {k: v if isinstance(v, str) else json.dumps(v) for k, v in data.items()})

    def finish(self) -> None:
        self._w.finish()
        self._fh.close()
