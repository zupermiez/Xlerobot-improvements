#!/usr/bin/env python
"""Read-only power monitor for the XLeRobot motor buses.

Polls every STS3215 on both boards and shows, per bus: how many motors answer,
min supply voltage, total current, max temperature and any error flags. Logs
every sample to CSV and prints an event line whenever a bus drops out or comes
back -- with how long it had been up and the last readings before it went.

Never writes to the motors (no torque, no motion), so it's safe to run with the
arms limp, or while moving them by hand. It can't run at the same time as a
teleop script (one program per serial port) -- for that, use
XLEROBOT_POWER_LOG=1 with the teleop script instead.

    python examples/xlerobot_power_monitor.py                 # logs to debug_logs/<time>_xlerobot_power_monitor/
    python examples/xlerobot_power_monitor.py --csv idle.csv --hz 10
"""

import argparse
import csv
import time
from functools import reduce

import scservo_sdk as scs

PORTS = ["/dev/ttyACM0", "/dev/ttyACM1"]
BAUD = 1_000_000
BUS_IDS = {"bus1": [1, 2, 3, 4, 5, 6, 7, 8], "bus2": [1, 2, 3, 4, 5, 6, 9, 10]}
BUS_LABEL = {"bus1": "left arm+head", "bus2": "right arm+wheels"}
MA_PER_UNIT = 6.5  # STS3215 Present_Current unit
STATUS_BITS = {0: "VOLT", 1: "SENSOR", 2: "TEMP", 3: "CURRENT", 5: "OVERLOAD"}


def sign_mag(v: int, bit: int) -> int:
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def status_str(bits: int) -> str:
    return "+".join(name for b, name in STATUS_BITS.items() if bits & (1 << b)) or "-"


class Port:
    def __init__(self, path: str):
        self.path = path
        self.ph = None
        self.pk = scs.PacketHandler(0)

    def open(self) -> bool:
        try:
            self.ph = scs.PortHandler(self.path)
            if not self.ph.openPort():
                self.ph = None
                return False
            self.ph.setBaudRate(BAUD)
            return True
        except Exception:
            self.ph = None
            return False

    def close(self):
        if self.ph is not None:
            try:
                self.ph.closePort()
            except Exception:
                pass
            self.ph = None

    def read_motor(self, motor_id: int):
        """Return dict of live values for one motor, or None if it doesn't answer."""
        if self.ph is None and not self.open():
            return None
        try:
            data, res, _ = self.pk.readTxRx(self.ph, motor_id, 56, 15)  # Present_Position..Present_Current
        except Exception:
            self.close()  # port vanished (USB unplug) -- reopen next time
            return None
        if res != scs.COMM_SUCCESS:
            return None
        w = lambda a: data[a] | (data[a + 1] << 8)  # noqa: E731
        return {
            "pos": w(0),
            "load_pct": sign_mag(w(4), 10) / 10,
            "volt": data[6] / 10,
            "temp": data[7],
            "status": data[9],
            "current_ma": sign_mag(w(13), 15) * MA_PER_UNIT,
        }


def identify(ports: list[Port]) -> dict[str, Port]:
    """bus2 is the port where wheel id 9 answers; the other is bus1."""
    has9 = [p for p in ports if p.read_motor(9) is not None]
    if len(has9) == 1:
        bus2 = has9[0]
        bus1 = next(p for p in ports if p is not bus2)
    else:
        print("WARNING: couldn't tell the boards apart (wheel id 9 not found on exactly one port); "
              "assuming ttyACM0=bus1, ttyACM1=bus2")
        bus1, bus2 = ports
    return {"bus1": bus1, "bus2": bus2}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", help="CSV path (default: power.csv in this run's debug_logs folder)")
    ap.add_argument("--hz", type=float, default=5.0, help="sample rate (default 5)")
    args = ap.parse_args()
    from lerobot.robots.xlerobot.debug_logs import start_session

    session = start_session()
    args.csv = args.csv or str(session.file("power.csv"))

    ports = [Port(p) for p in PORTS]
    buses = identify(ports)
    for name, port in buses.items():
        print(f"{name} ({BUS_LABEL[name]}) = {port.path}")
    print(f"Logging to {args.csv}  --  Ctrl+C to stop\n")

    f = open(args.csv, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(["t_s", "bus", "port", "id", "alive", "volt", "current_ma", "load_pct", "temp", "status", "pos"])

    t0 = time.time()
    state = {name: {"up_since": None, "alive": None, "last": None} for name in buses}
    min_v = {name: None for name in buses}
    peak_ma = {name: 0.0 for name in buses}
    period = 1.0 / args.hz
    last_print = 0.0

    def ts():
        return f"[{time.strftime('%H:%M:%S')} +{time.time() - t0:6.1f}s]"

    try:
        while True:
            loop_start = time.time()
            summary = {}
            for name, port in buses.items():
                readings = {}
                for mid in BUS_IDS[name]:
                    r = port.read_motor(mid)
                    readings[mid] = r
                    row = [f"{time.time() - t0:.2f}", name, port.path, mid, int(r is not None)]
                    row += [r["volt"], r["current_ma"], r["load_pct"], r["temp"], r["status"], r["pos"]] if r else [""] * 6
                    writer.writerow(row)
                alive = [r for r in readings.values() if r]
                n_alive, n_total = len(alive), len(readings)
                s = state[name]
                agg = None
                if alive:
                    agg = {
                        "vmin": min(r["volt"] for r in alive),
                        "ma": sum(r["current_ma"] for r in alive),
                        "tmax": max(r["temp"] for r in alive),
                        "status": status_str(reduce(lambda a, b: a | b, (r["status"] for r in alive))),
                    }
                    min_v[name] = agg["vmin"] if min_v[name] is None else min(min_v[name], agg["vmin"])
                    peak_ma[name] = max(peak_ma[name], agg["ma"])
                    silent = [mid for mid, r in readings.items() if r is None]
                else:
                    silent = list(readings)

                # Events on change of how many motors answer.
                if s["alive"] is None:
                    print(f"{ts()} {name}: {n_alive}/{n_total} motors answering at start"
                          + (f" (silent: {silent})" if silent and alive else ""))
                    s["up_since"] = time.time() if alive else None
                elif n_alive != s["alive"]:
                    if n_alive == 0:
                        up = f"after {time.time() - s['up_since']:.1f}s up" if s["up_since"] else ""
                        last = s["last"]
                        last_txt = (f"; last reading {last['vmin']:.1f} V, {last['ma']:.0f} mA total, "
                                    f"flags {last['status']}") if last else ""
                        print(f"{ts()} *** {name}: ALL MOTORS SILENT {up}{last_txt}")
                        s["up_since"] = None
                    elif s["alive"] == 0:
                        print(f"{ts()} *** {name}: back -- {n_alive}/{n_total} answering, "
                              f"{agg['vmin']:.1f} V (torque will be OFF if they power-cycled)")
                        s["up_since"] = time.time()
                    else:
                        print(f"{ts()} *** {name}: {n_alive}/{n_total} answering (silent: {silent})")
                s["alive"] = n_alive
                if agg:
                    s["last"] = agg
                summary[name] = (n_alive, n_total, agg)
            f.flush()

            if time.time() - last_print >= 1.0:
                last_print = time.time()
                parts = []
                for name, (n_alive, n_total, agg) in summary.items():
                    if agg:
                        parts.append(f"{name} {n_alive}/{n_total} {agg['vmin']:4.1f}V {agg['ma']:5.0f}mA "
                                     f"{agg['tmax']}°C {agg['status']}")
                    else:
                        parts.append(f"{name} 0/{n_total} ---- SILENT ----")
                print(f"\r{ts()} " + " | ".join(parts) + "   ", end="", flush=True)

            time.sleep(max(0.0, period - (time.time() - loop_start)))
    except KeyboardInterrupt:
        pass
    finally:
        f.close()
        for p in ports:
            p.close()
        print("\n\nSummary:")
        for name in buses:
            mv = f"{min_v[name]:.1f} V" if min_v[name] is not None else "n/a"
            print(f"  {name}: lowest voltage {mv}, peak total current {peak_ma[name]:.0f} mA")
        print(f"CSV: {args.csv}")


if __name__ == "__main__":
    main()
