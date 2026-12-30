"""Motor health readings taken inside the control loop, one register sync_read per tick.

The control thread is the only one allowed to touch the serial ports, so telemetry can't use
its own thread. Each `tick()` reads one (bus, register) pair, rotating through
temperature / voltage / current / load / status on every active bus. At 50 Hz with 2 buses that's
every register refreshed every 0.2 s, for ~1-2 ms of bus time per tick.

A failed read is recorded, never raised. If the bus is really gone, the next position read in
the control loop raises and the supervisor starts recovery.

Temperatures are the median of the last TEMP_WINDOW readings (~2 s). On 2026-12-30 single garbage
readings (33 -> 150 -> 33 °C) disengaged the robot. A real rise still shows after ~1 s, and a garbage
low reading can't hide it. `temp_raw` is the last reading, `temp_glitches` counts the outliers.
"""

from __future__ import annotations

import time
from collections import deque
from statistics import median_high

from ...xlerobot.power_log import MA_PER_UNIT, _status_str

REGISTERS = ("Present_Temperature", "Present_Voltage", "Present_Current", "Present_Load", "Status")
TEMP_WARN_C = 55
TEMP_STOP_C = 65
TEMP_WINDOW = 9  # readings, one per motor every 0.2 s at 50 Hz with 2 buses
TEMP_GLITCH_C = 15  # a reading this far from the median counts as a glitch


def _sm(v: int, bit: int) -> int:
    """Feetech sign-magnitude, if lerobot hasn't already decoded the sign."""
    if v < 0:
        return v
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def _convert(register: str, raw: int) -> float | int:
    if register == "Present_Voltage":
        return raw / 10
    if register == "Present_Current":
        return round(abs(_sm(raw, 15)) * MA_PER_UNIT)
    if register == "Present_Load":
        return abs(_sm(raw, 10)) / 10  # % of max torque
    return raw


FIELD = {"Present_Temperature": "temp", "Present_Voltage": "volt", "Present_Current": "ma",
         "Present_Load": "load", "Status": "status"}


class Telemetry:
    def __init__(self, robot, every_n_ticks: int = 1):
        self.robot = robot
        self.every = max(1, every_n_ticks)
        self.motors: dict[str, dict] = {}  # motor -> {"bus", "temp", "volt", "ma", "load", "status", "t"}
        self._temps: dict[str, deque[int]] = {}  # motor -> last raw temperatures
        self.bus_errors: dict[str, int] = {}
        self.bus_last_error: dict[str, str] = {}
        self._tick = 0
        self._i = 0

    def _read(self, bus_name: str, register: str) -> dict[str, int]:
        if hasattr(self.robot, "read_register"):  # fake robot
            return self.robot.read_register(bus_name, register)
        bus = self.robot.bus_by_name(bus_name)
        return bus.sync_read(register, list(bus.motors), normalize=False)

    def tick(self) -> None:
        self._tick += 1
        if self._tick % self.every:
            return
        buses = [n for n, b in self.robot.active_buses().items() if b.is_connected]
        if not buses:
            return
        pairs = [(b, r) for b in buses for r in REGISTERS]
        bus_name, register = pairs[self._i % len(pairs)]
        self._i += 1
        try:
            values = self._read(bus_name, register)
        except Exception as e:
            self.bus_errors[bus_name] = self.bus_errors.get(bus_name, 0) + 1
            self.bus_last_error[bus_name] = str(e)[:160]
            return
        now = time.time()
        for motor, raw in values.items():
            m = self.motors.setdefault(motor, {"bus": bus_name})
            value = _convert(register, int(raw))
            if register == "Present_Temperature":
                window = self._temps.setdefault(motor, deque(maxlen=TEMP_WINDOW))
                window.append(value)
                m["temp_raw"] = value
                value = median_high(window)
                m["temp_glitches"] = m.get("temp_glitches", 0) + (abs(m["temp_raw"] - value) >= TEMP_GLITCH_C)
            m[FIELD[register]] = value
            m["t"] = now

    def hottest(self, prefix: str) -> tuple[str | None, float]:
        """(motor, °C) of the hottest motor whose name starts with prefix."""
        best, temp = None, float("-inf")
        for name, m in self.motors.items():
            if name.startswith(prefix) and m.get("temp", float("-inf")) > temp:
                best, temp = name, m["temp"]
        return best, temp

    def snapshot(self) -> dict:
        now = time.time()
        motors = {}
        for name, m in self.motors.items():
            d = {k: v for k, v in m.items() if k != "t"}
            d["age"] = round(now - m.get("t", now), 1)
            d["flags"] = _status_str(int(m.get("status", 0)))
            motors[name] = d
        return {"motors": motors, "bus_errors": dict(self.bus_errors), "bus_last_error": dict(self.bus_last_error)}
