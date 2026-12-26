"""Frame decoders: copies of the robot's own layouts.

  IMU:       lib/imu/ImuReader.cpp   (0x515 gyro x,y | 0x516 gyro z, acc x | 0x517 acc y,z; float32 LE;
             acc negated: the LPMS-IG1 reports the gravity direction, the reader stages specific force in g)
  MIT cmd:   lib/motor/Motor.cpp     Motor::setMitControl packing
  feedback:  lib/motor/Motor.cpp     Motor::parseMotorStateData
  params:    lib/motor/Motor.cpp     Motor::parseMotorParamData, CanBus::dispatch (0x7FF)
  payloads:  lib/motor/DmFrame.h     enable FC, disable FD, set zero FE, clear error FB
  scaling:   lib/utility/Utility.cpp uintToDouble / doubleToUint
  status:    tools/DamiaoSimulator.cpp MotorStatus
Change these together with the C++.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Optional

from .limits import Limits

IMU_BASE_ID = 0x515
IMU_FRAMES = 3
# ImuReader multiplies the device acceleration by this (imu.acc_convention gravity_vector, config.yaml):
# the LPMS-IG1 calibrated accelerometer reports the gravity direction (z = -1 g upright, bench 2026-12-26),
# the staged imu_acc is specific force, +1 g on z. Pass acc_sign=1.0 to ImuAssembler for raw device values.
IMU_ACC_SIGN = -1.0
MOTOR_IDS = range(1, 11)
FEEDBACK_OFFSET = 0x10
BROADCAST_ID = 0x7FF

KP_RANGE = (0.0, 500.0)
KD_RANGE = (0.0, 5.0)

STATUS_NAMES = {
    0x0: "disabled",
    0x1: "enabled",
    0x8: "overvoltage",
    0x9: "undervoltage",
    0xA: "overcurrent",
    0xB: "mos_overtemp",
    0xC: "coil_overtemp",
    0xD: "comm_lost",
    0xE: "overload",
}

CONTROL_PAYLOADS = {
    0xFC: "enable",
    0xFD: "disable",
    0xFE: "set_zero",
    0xFB: "clear_error",
}

# lib/motor/Common.h enum class RID
RID_NAMES = {
    0: "UV_Value", 1: "KT_Value", 2: "OT_Value", 3: "OC_Value", 4: "ACC", 5: "DEC", 6: "MAX_SPD",
    7: "MST_ID", 8: "ESC_ID", 9: "TIMEOUT", 10: "CTRL_MODE", 11: "Damp", 12: "Inertia", 13: "hw_ver",
    14: "sw_ver", 15: "SN", 16: "NPP", 17: "Rs", 18: "LS", 19: "Flux", 20: "Gr", 21: "PMAX", 22: "VMAX",
    23: "TMAX", 24: "I_BW", 25: "KP_ASR", 26: "KI_ASR", 27: "KP_APR", 28: "KI_APR", 29: "OV_Value",
    30: "GREF", 31: "Deta", 32: "V_BW", 33: "IQ_c1", 34: "VL_c1", 35: "can_br", 36: "sub_ver",
    50: "u_off", 51: "v_off", 52: "k1", 53: "k2", 54: "m_off", 55: "dir",
}
# Motor::parseMotorParamData: these registers are uint32, every other one is float32.
UINT32_RIDS = set(range(7, 11)) | set(range(13, 17)) | {35, 36}


def uint_to_double(x: int, lo: float, hi: float, bits: int) -> float:
    """lib/utility/Utility.cpp uintToDouble."""
    return (x / ((1 << bits) - 1)) * (hi - lo) + lo


def double_to_uint(x: float, lo: float, hi: float, bits: int) -> int:
    """lib/utility/Utility.cpp doubleToUint (clamps, truncates)."""
    x = min(max(x, lo), hi)
    return int(((x - lo) / (hi - lo)) * ((1 << bits) - 1))


# ---------------------------------------------------------------- IMU

@dataclass
class ImuSample:
    gyro: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    acc: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    frames_seen: int = 0


def decode_imu_pair(data: bytes) -> tuple[float, float]:
    f0, f1 = struct.unpack("<ff", data[:8])
    return f0, f1


class ImuAssembler:
    """Collects 0x515, 0x516, 0x517 into one sample; emits when the third frame of a cycle arrives (ImuReader.cpp).

    acc is scaled by acc_sign like the reader does (IMU_ACC_SIGN: device gravity direction to specific force).
    """

    def __init__(self, base_id: int = IMU_BASE_ID, acc_sign: float = IMU_ACC_SIGN):
        self.base_id = base_id
        self.acc_sign = acc_sign
        self.current: Optional[ImuSample] = None
        self.incomplete_cycles = 0

    def accepts(self, can_id: int) -> bool:
        return self.base_id <= can_id < self.base_id + IMU_FRAMES

    def feed(self, can_id: int, data: bytes) -> Optional[ImuSample]:
        if len(data) < 8:
            return None
        offset = can_id - self.base_id
        if offset == 0:
            if self.current is not None and self.current.frames_seen != IMU_FRAMES:
                self.incomplete_cycles += 1
            self.current = ImuSample()
        if self.current is None:
            return None  # cycle started mid-way; wait for the next 0x515
        f0, f1 = decode_imu_pair(data)
        s = self.current
        if offset == 0:
            s.gyro[0], s.gyro[1] = f0, f1
        elif offset == 1:
            s.gyro[2], s.acc[0] = f0, self.acc_sign * f1
        elif offset == 2:
            s.acc[1], s.acc[2] = self.acc_sign * f0, self.acc_sign * f1
        s.frames_seen += 1
        if offset == IMU_FRAMES - 1 and s.frames_seen == IMU_FRAMES:
            self.current = None
            return s
        return None


# ---------------------------------------------------------------- motors

@dataclass
class MitCommand:
    kind: str  # mit | enable | disable | set_zero | clear_error | unknown
    q: Optional[float] = None
    dq: Optional[float] = None
    kp: Optional[float] = None
    kd: Optional[float] = None
    tau: Optional[float] = None


def encode_mit(q: float, dq: float, kp: float, kd: float, tau: float, lim: Limits) -> bytes:
    """Motor::setMitControl packing, used by the fixture and the round-trip test."""
    q_u = double_to_uint(q, -lim.p_max, lim.p_max, 16)
    dq_u = double_to_uint(dq, -lim.v_max, lim.v_max, 12)
    kp_u = double_to_uint(kp, *KP_RANGE, 12)
    kd_u = double_to_uint(kd, *KD_RANGE, 12)
    tau_u = double_to_uint(tau, -lim.t_max, lim.t_max, 12)
    return bytes([
        (q_u >> 8) & 0xFF,
        q_u & 0xFF,
        dq_u >> 4,
        ((dq_u & 0xF) << 4) | ((kp_u >> 8) & 0xF),
        kp_u & 0xFF,
        kd_u >> 4,
        ((kd_u & 0xF) << 4) | ((tau_u >> 8) & 0xF),
        tau_u & 0xFF,
    ])


def mit_integers(data: bytes) -> tuple[int, int, int, int, int]:
    q_u = (data[0] << 8) | data[1]
    dq_u = (data[2] << 4) | (data[3] >> 4)
    kp_u = ((data[3] & 0xF) << 8) | data[4]
    kd_u = (data[5] << 4) | (data[6] >> 4)
    tau_u = ((data[6] & 0xF) << 8) | data[7]
    return q_u, dq_u, kp_u, kd_u, tau_u


def decode_command(data: bytes, lim: Limits) -> MitCommand:
    if len(data) < 8:
        return MitCommand("unknown")
    if data[:7] == b"\xff" * 7 and data[7] in CONTROL_PAYLOADS:
        return MitCommand(CONTROL_PAYLOADS[data[7]])
    q_u, dq_u, kp_u, kd_u, tau_u = mit_integers(data)
    return MitCommand(
        "mit",
        q=uint_to_double(q_u, -lim.p_max, lim.p_max, 16),
        dq=uint_to_double(dq_u, -lim.v_max, lim.v_max, 12),
        kp=uint_to_double(kp_u, *KP_RANGE, 12),
        kd=uint_to_double(kd_u, *KD_RANGE, 12),
        tau=uint_to_double(tau_u, -lim.t_max, lim.t_max, 12),
    )


@dataclass
class Feedback:
    motor_id: int
    status: int
    status_name: str
    q: float
    dq: float
    tau: float
    t_mos: int
    t_rotor: int


def encode_feedback(motor_id: int, status: int, q: float, dq: float, tau: float, t_mos: int, t_rotor: int, lim: Limits) -> bytes:
    """Inverse of Motor::parseMotorStateData, as DamiaoSimulator.cpp builds it."""
    q_u = double_to_uint(q, -lim.p_max, lim.p_max, 16)
    dq_u = double_to_uint(dq, -lim.v_max, lim.v_max, 12)
    tau_u = double_to_uint(tau, -lim.t_max, lim.t_max, 12)
    return bytes([
        (motor_id & 0xF) | ((status & 0xF) << 4),
        (q_u >> 8) & 0xFF,
        q_u & 0xFF,
        (dq_u >> 4) & 0xFF,
        ((dq_u & 0xF) << 4) | ((tau_u >> 8) & 0xF),
        tau_u & 0xFF,
        t_mos & 0xFF,
        t_rotor & 0xFF,
    ])


def decode_feedback(can_id: int, data: bytes, lim: Limits) -> Optional[Feedback]:
    """Motor::parseMotorStateData. The motor id comes from the CAN id (reply id = id + 0x10)."""
    if len(data) < 8:
        return None
    status = (data[0] >> 4) & 0xF
    q_u = (data[1] << 8) | data[2]
    dq_u = (data[3] << 4) | (data[4] >> 4)
    tau_u = ((data[4] & 0xF) << 8) | data[5]
    return Feedback(
        motor_id=can_id - FEEDBACK_OFFSET,
        status=status,
        status_name=STATUS_NAMES.get(status, f"unknown_{status:x}"),
        q=uint_to_double(q_u, -lim.p_max, lim.p_max, 16),
        dq=uint_to_double(dq_u, -lim.v_max, lim.v_max, 12),
        tau=uint_to_double(tau_u, -lim.t_max, lim.t_max, 12),
        t_mos=data[6],
        t_rotor=data[7],
    )


@dataclass
class ParamMessage:
    motor_id: int
    rid: int
    rid_name: str
    op: str  # read | write
    value: float | int


def decode_param(data: bytes) -> Optional[ParamMessage]:
    """Motor::parseMotorParamData for a 0x7FF frame; None when byte 2 is not 0x33 or 0x55."""
    if len(data) < 8 or data[2] not in (0x33, 0x55):
        return None
    motor_id = data[0] | (data[1] << 8)
    rid = data[3]
    if rid in UINT32_RIDS:
        value: float | int = struct.unpack("<I", data[4:8])[0]
    else:
        value = struct.unpack("<f", data[4:8])[0]
    return ParamMessage(motor_id, rid, RID_NAMES.get(rid, f"rid_{rid}"), "read" if data[2] == 0x33 else "write", value)


def is_command_id(can_id: int) -> bool:
    return can_id in MOTOR_IDS


def is_feedback_id(can_id: int) -> bool:
    return (can_id - FEEDBACK_OFFSET) in MOTOR_IDS
