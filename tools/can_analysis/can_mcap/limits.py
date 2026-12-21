"""Motor type and limits per CAN id, from config/config.yaml (design D5).

Only the keys below are read, with a deliberately small parser so the tool
needs no YAML dependency:
  motor.types.<NAME>.{position_max, velocity_max, torque_max}
  motor.legs.<leg>.{device_ids, motor_type}
"""

from __future__ import annotations

import re
from dataclasses import dataclass


@dataclass(frozen=True)
class Limits:
    type_name: str
    p_max: float
    v_max: float
    t_max: float


# Values of lib/motor/Common.h MOTOR_LIMIT_PARAMS, used when no config is readable.
BUILTIN_TYPES = {
    "DM8009": Limits("DM8009", 12.5, 45.0, 54.0),
    "DM10010L": Limits("DM10010L", 12.5, 25.0, 200.0),
}

_KEY = re.compile(r"^(\s*)([A-Za-z_][A-Za-z0-9_]*):\s*(.*?)\s*(#.*)?$")


def _strip_comment(v: str) -> str:
    return v.split("#", 1)[0].strip()


def parse_config(text: str) -> tuple[dict[str, Limits], dict[int, str]]:
    """Return (types by name, motor type by device id) from the motor: section."""
    types: dict[str, Limits] = {}
    id_to_type: dict[int, str] = {}
    path: list[tuple[int, str]] = []  # (indent, key)
    pending_types: dict[str, dict[str, float]] = {}
    pending_legs: dict[str, dict[str, object]] = {}
    for raw in text.splitlines():
        if not raw.strip() or raw.lstrip().startswith("#"):
            continue
        m = _KEY.match(raw)
        if not m:
            continue
        indent = len(m.group(1))
        key = m.group(2)
        value = _strip_comment(m.group(3))
        while path and path[-1][0] >= indent:
            path.pop()
        path.append((indent, key))
        keys = [k for _, k in path]
        if len(keys) == 4 and keys[0] == "motor" and keys[1] == "types":
            pending_types.setdefault(keys[2], {})
            if key in ("position_max", "velocity_max", "torque_max") and value:
                pending_types[keys[2]][key] = float(value)
        elif len(keys) == 4 and keys[0] == "motor" and keys[1] == "legs":
            leg = pending_legs.setdefault(keys[2], {})
            if key == "device_ids" and value:
                leg["device_ids"] = [int(x) for x in re.findall(r"-?\d+", value)]
            elif key == "motor_type" and value:
                leg["motor_type"] = value
    for name, vals in pending_types.items():
        if {"position_max", "velocity_max", "torque_max"} <= vals.keys():
            types[name] = Limits(name, vals["position_max"], vals["velocity_max"], vals["torque_max"])
    for leg in pending_legs.values():
        for dev in leg.get("device_ids", []):
            if "motor_type" in leg:
                id_to_type[int(dev)] = str(leg["motor_type"])
    return types, id_to_type


class MotorLimits:
    def __init__(self, config_path: str | None, overrides: dict[int, str] | None = None):
        self.types: dict[str, Limits] = dict(BUILTIN_TYPES)
        self.id_to_type: dict[int, str] = {}
        self.source = "builtin"
        if config_path:
            try:
                with open(config_path, encoding="utf-8") as fh:
                    types, id_map = parse_config(fh.read())
                if types:
                    self.types.update(types)
                self.id_to_type = id_map
                self.source = config_path
            except OSError:
                self.source = "builtin (config not readable)"
        for dev, name in (overrides or {}).items():
            if name not in self.types:
                raise ValueError(f"unknown motor type {name!r}; known: {sorted(self.types)}")
            self.id_to_type[dev] = name

    def for_id(self, dev: int) -> Limits:
        name = self.id_to_type.get(dev, "DM8009")
        return self.types[name]

    def as_metadata(self, ids: range = range(1, 11)) -> dict[str, dict[str, float | str]]:
        out = {}
        for dev in ids:
            lim = self.for_id(dev)
            out[str(dev)] = {"type": lim.type_name, "p_max": lim.p_max, "v_max": lim.v_max, "t_max": lim.t_max}
        return out
