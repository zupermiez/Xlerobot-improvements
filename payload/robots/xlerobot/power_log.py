"""Opt-in motor power telemetry for XLeRobot (3-omniwheel and 2-wheel variants).

Enable by setting XLEROBOT_POWER_LOG=1 before running any teleop script. The CSV goes into the
run's folder, debug_logs/<time>_<script>/power.csv (see debug_logs.py), so runs never overwrite each other.
Every control cycle (rate-limited to `max_hz`), each bus's Present_Voltage,
Present_Current and Status are sync-read and appended to the CSV, one row per bus.
When a bus stops answering, the last good readings before the dropout are logged
as a warning -- that's the moment that tells a supply cutting out (current spike,
then silence) apart from a sagging connection (voltage sliding down first).

Costs ~3 extra sync reads per bus per sample, so it's off by default. For idle /
hand-moved diagnostics without a teleop script, use examples/xlerobot_power_monitor.py.
"""

import csv
import logging
import os
import time

from lerobot.motors.feetech import FeetechMotorsBus

from .debug_logs import start_session

logger = logging.getLogger(__name__)

MA_PER_UNIT = 6.5  # STS3215 Present_Current unit
STATUS_BITS = {0: "VOLT", 1: "SENSOR", 2: "TEMP", 3: "CURRENT", 5: "OVERLOAD"}


def _status_str(bits: int) -> str:
    return "+".join(name for b, name in STATUS_BITS.items() if bits & (1 << b)) or "-"


class PowerLogger:
    def __init__(self, path: str, buses: dict[str, FeetechMotorsBus], max_hz: float = 20.0):
        self.path = path
        self.buses = buses
        self.min_period = 1.0 / max_hz
        self.t0 = time.time()
        self.last_sample = 0.0
        self.last_good: dict[str, dict] = {}
        self.up: dict[str, bool] = {}
        self.min_v: dict[str, float] = {}
        self.peak_ma: dict[str, float] = {}
        self._file = open(path, "w", newline="")
        self._csv = csv.writer(self._file)
        self._csv.writerow(
            ["t_s", "bus", "port", "alive", "n_motors", "volt_min", "volt_max", "current_ma_total",
             "current_ma_max", "max_current_motor", "status_flags", "error"]
        )
        logger.warning(f"Power logging enabled -> {path}")

    @classmethod
    def from_env(cls, buses: dict[str, FeetechMotorsBus]) -> "PowerLogger | None":
        value = os.environ.get("XLEROBOT_POWER_LOG", "").strip()
        if value.lower() in ("", "0", "false", "no", "off"):
            return None
        # Any other value (1, or an old-style file name) logs into the run folder -- no overwriting.
        return cls(str(start_session().file("power.csv")), buses)

    def sample(self, force: bool = False) -> None:
        now = time.time()
        if not force and now - self.last_sample < self.min_period:
            return
        self.last_sample = now
        t = f"{now - self.t0:.3f}"
        for name, bus in self.buses.items():
            motors = list(bus.motors)
            if not motors or not bus.is_connected:
                continue
            try:
                volt = bus.sync_read("Present_Voltage", motors, normalize=False)
                cur_raw = bus.sync_read("Present_Current", motors, normalize=False)
                status = bus.sync_read("Status", motors, normalize=False)
            except Exception as e:  # ConnectionError when the motors go silent
                self._csv.writerow([t, name, bus.port, 0, len(motors), "", "", "", "", "", "", str(e)[:120]])
                if self.up.get(name, True):
                    last = self.last_good.get(name)
                    last_txt = (
                        f"last good reading {now - last['t']:.2f}s earlier: {last['vmin']:.1f}-{last['vmax']:.1f} V, "
                        f"{last['ma']:.0f} mA total (max {last['ma_max']:.0f} mA on {last['ma_motor']}), "
                        f"flags {last['flags']}"
                        if last else "no good reading yet"
                    )
                    logger.warning(f"[power] {name} ({bus.port}) stopped answering; {last_txt}")
                self.up[name] = False
                continue

            ma = {m: (-(v & 0x7FFF) if v & 0x8000 else v) * MA_PER_UNIT for m, v in cur_raw.items()}
            ma_abs = {m: abs(v) for m, v in ma.items()}
            ma_motor = max(ma_abs, key=ma_abs.get)
            flags = 0
            for v in status.values():
                flags |= v
            vmin, vmax = min(volt.values()) / 10, max(volt.values()) / 10
            total = sum(ma_abs.values())
            self._csv.writerow(
                [t, name, bus.port, 1, len(motors), vmin, vmax, round(total), round(ma_abs[ma_motor]),
                 ma_motor, _status_str(flags), ""]
            )
            if not self.up.get(name, True):
                logger.warning(f"[power] {name} ({bus.port}) answering again at {vmin:.1f} V")
            if flags:
                logger.warning(f"[power] {name}: motor error flags {_status_str(flags)}")
            self.up[name] = True
            self.last_good[name] = {
                "t": now, "vmin": vmin, "vmax": vmax, "ma": total,
                "ma_max": ma_abs[ma_motor], "ma_motor": ma_motor, "flags": _status_str(flags),
            }
            self.min_v[name] = min(self.min_v.get(name, vmin), vmin)
            self.peak_ma[name] = max(self.peak_ma.get(name, 0.0), total)
        self._file.flush()

    def close(self) -> None:
        if self._file.closed:
            return
        self._file.close()
        for name in self.buses:
            if name in self.min_v:
                logger.warning(
                    f"[power] {name}: lowest {self.min_v[name]:.1f} V, peak {self.peak_ma[name]:.0f} mA total"
                )
        logger.warning(f"[power] log saved to {self.path}")
