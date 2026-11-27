#!/usr/bin/env python
"""Debug a Feetech servo bus that stops answering: which motor, which motion, power or data.

Close teleop / motor_dashboard.py first -- one process per port.

Modes:
  --info              read-only: firmware + protection/EEPROM settings of every id, differences flagged.
  --watch             torque stays OFF. Polls for --hold s and prints a line every 0.5 s with the arm
                      joint positions and any failing id. Move the arm BY HAND, press/flex each cable
                      and connector: failures with no motor powered = cable / connector / servo board.
  (default)           torque on one --ids motor at a time (holding where it is), bus watched after each.
  --wiggle ID [ID..]  afterwards move each listed motor (--together: all at once) up to --amp ticks
                      toward mid-range and back (never into an end stop), one out-and-back per --period s.
  --with-wheels       afterwards stream Goal_Velocity=0 to wheels 9/10 like teleop does.

    python examples/bus_torque_bisect.py --info
    python examples/bus_torque_bisect.py --watch --hold 120 --note "flexing ID3 cables"
    python examples/bus_torque_bisect.py --hold 5 --wiggle 1 2 3 4 5 6
    python examples/bus_torque_bisect.py --ids 1 2 --wiggle 2 --note "ID3 torque off"
    python examples/bus_torque_bisect.py --port /dev/ttyACM1 --hold 40   # cross-bus test, 2nd terminal

Every run is saved under debug_logs/<date_time>_bus_torque_bisect/ (and listed in debug_logs/index.tsv):
  console.txt  what was printed      events.csv  every bus transaction (time, phase, id, result,
  info.json    servo settings                    latency, values, commanded goal, raw bytes on failure)
  meta.json    args/note/outcome     kernel.log  kernel messages during the run (USB/serial events)

Reply classes: ok | timeout (no bytes) | short (cut off) | checksum (full length, bits wrong) |
low (mostly 0x00 = line pulled low) | garbage (no header) | wrong_id (another servo answered) |
badlen | implausible (checksum passed but values impossible -> corruption that slipped through
Feetech's 1-byte checksum) | serial (OS-level port error). Single-sample temperature/voltage
blips in otherwise valid replies are the servo's own sensor noise: counted as "glitches", not failures. The servo's own error bits in each
reply (VOLT/ANGLE/HEAT/CURRENT/OVERLOAD) and the USB adapter's framing/break counters are logged too.

When the bus fails, a post-mortem pings every id for 5 s and reads Torque_Enable back. Servos boot
with torque OFF: all torqued motors back with torque off -> they lost power; still on -> they kept
power and only the data was lost; only one off -> that servo rebooted or tripped its protection.
"""

import argparse
import csv
import fcntl
import glob
import json
import math
import os
import re
import struct
import subprocess
import sys
import time
from collections import Counter
from datetime import datetime

import serial

BAUD = 1_000_000
ADDR_TORQUE, ADDR_GOAL, ADDR_GOAL_VEL, ADDR_PRESENT = 40, 42, 46, 56
LIVE_LEN = 15  # 56..70: pos, speed, load, volt, temp, regwrite, status, moving, -, -, current
MID = 2048  # calibration puts every joint's mid-range here
REPLY_TIMEOUT_S = 0.01
MAX_TEMP_C = 60  # abort a hold before the servo's own ~70 C protection; --max-temp to change
INST_PING, INST_READ, INST_WRITE = 1, 2, 3
STATUS = {0: "VOLT", 1: "SENSOR", 2: "TEMP", 3: "CURRENT", 4: "ANGLE", 5: "OVERLOAD"}  # Status reg 65
ERRBITS = {0: "VOLT", 1: "ANGLE", 2: "HEAT", 3: "CURRENT", 5: "OVERLOAD"}  # error byte of every reply
TAG = {"timeout": "t", "short": "s", "checksum": "C", "low": "L", "garbage": "G", "wrong_id": "W",
       "badlen": "B", "implausible": "?", "serial": "X"}
EEPROM_FIELDS = [  # name, addr, size
    ("fw_major", 0, 1), ("fw_minor", 1, 1), ("model", 3, 2), ("id", 5, 1), ("baud", 6, 1),
    ("return_delay", 7, 1), ("status_level", 8, 1), ("min_pos", 9, 2), ("max_pos", 11, 2),
    ("max_temp_C", 13, 1), ("max_volt_dV", 14, 1), ("min_volt_dV", 15, 1), ("max_torque", 16, 2),
    ("phase", 18, 1), ("unload_cond", 19, 1), ("led_alarm", 20, 1), ("P", 21, 1), ("D", 22, 1),
    ("I", 23, 1), ("min_startup", 24, 2), ("cw_deadzone", 26, 1), ("ccw_deadzone", 27, 1),
    ("protect_current", 28, 2), ("angular_res", 30, 1), ("homing_offset", 31, 2), ("mode", 33, 1),
    ("protect_torque", 34, 1), ("protect_time", 35, 1), ("overload_torque", 36, 1), ("vel_P", 37, 1),
    ("overcurrent_time", 38, 1), ("vel_I", 39, 1), ("torque_enable", 40, 1), ("acceleration", 41, 1),
    ("goal_pos", 42, 2), ("torque_limit", 48, 2), ("lock", 55, 1),
]
PER_MOTOR = {"id", "min_pos", "max_pos", "homing_offset", "goal_pos", "torque_enable"}  # expected to differ


def u16(b, i):
    return b[i] | (b[i + 1] << 8)


def sgn(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def bits(v, table):
    return "+".join(n for b, n in table.items() if v & (1 << b)) or "-"


def icount(fd):
    """UART error counters from the driver (cdc_acm fills frame/overrun/parity/brk). None if unsupported."""
    buf = bytearray(80)
    try:
        fcntl.ioctl(fd, 0x545D, buf)  # TIOCGICOUNT
    except OSError:
        return None
    v = struct.unpack("20i", bytes(buf))
    return dict(zip(["cts", "dsr", "rng", "dcd", "rx", "tx", "frame", "overrun", "parity", "brk",
                     "buf_overrun"], v[:11], strict=True))


def port_holders(port):
    real, me, out = os.path.realpath(port), os.getpid(), []
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            for fd in os.scandir(f"/proc/{pid}/fd"):
                if os.readlink(fd.path) == real:
                    cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode().strip()
                    out.append(f"{pid} {cmd[:80]}")
                    break
        except OSError:
            continue
    return out


def by_id(port):
    real = os.path.realpath(port)
    for p in glob.glob("/dev/serial/by-id/*"):
        if os.path.realpath(p) == real:
            return os.path.basename(p)
    return None


def parse(raw, i, n):
    """Classify a reply to a request to id i expecting n data bytes -> (result, err_byte, data)."""
    if not raw:
        return "timeout", None, None
    k = raw.find(b"\xff\xff")
    while 0 <= k and k + 2 < len(raw) and raw[k + 2] == 0xFF:  # tolerate extra 0xFF preamble
        k += 1
    if k < 0:
        res = "garbage"
    else:
        p = raw[k:]
        if len(p) < 4 or len(p) < 4 + p[3]:
            res = "short"
        else:
            ln = p[3]
            if (~sum(p[2:3 + ln])) & 0xFF != p[3 + ln]:
                res = "checksum"
            elif p[2] != i:
                res = "wrong_id"
            elif ln != n + 2:
                res = "badlen"
            else:
                return "ok", p[4], bytes(p[5:5 + n])
    if len(raw) >= 3 and raw.count(0) >= 0.6 * len(raw):
        res = "low"
    return res, None, None


class EventLog:
    COLS = ["t", "phase", "id", "op", "result", "lat_ms", "err", "pos", "speed", "load_pct", "volt",
            "temp", "status", "moving", "ma", "goal", "raw"]

    def __init__(self, path):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.COLS)
        self.t0, self.phase = time.perf_counter(), "start"

    def row(self, **kw):
        kw.setdefault("phase", self.phase)
        kw["t"] = f"{time.perf_counter() - self.t0:.4f}"
        self.w.writerow([kw.get(c, "") for c in self.COLS])

    def close(self):
        self.f.close()


class Bus:
    """Raw Feetech protocol 0 on a serial port, so every reply byte can be classified and logged."""

    def __init__(self, port, log):
        self.port, self.log = port, log
        try:
            self.ser = serial.Serial(port, BAUD, timeout=REPLY_TIMEOUT_S, write_timeout=0.2)
        except (serial.SerialException, OSError) as e:
            sys.exit(f"can't open {port}: {e}")
        self.ic_last = icount(self.ser.fileno())

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def txrx(self, i, inst, params, n):
        body = [i, len(params) + 2, inst, *params]
        pkt = bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])
        try:
            self.ser.reset_input_buffer()
            t0 = time.perf_counter()
            self.ser.write(pkt)
            raw = self.ser.read(6 + n)
            lat = (time.perf_counter() - t0) * 1000
            if self.ser.in_waiting:  # trailing bytes: a second talker or line noise
                raw += self.ser.read(self.ser.in_waiting)
        except (serial.SerialException, OSError) as e:
            self.log.row(id=i, op=f"inst{inst}", result="serial", raw=str(e)[:60])
            return "serial", None, None, b"", 0.0
        res, err, data = parse(raw, i, n)
        return res, err, data, raw, lat

    def live(self, i):
        """-> (values or None, result, latency_ms)"""
        res, err, data, raw, lat = self.txrx(i, INST_READ, [ADDR_PRESENT, LIVE_LEN], LIVE_LEN)
        v = None
        if res == "ok":
            d = data
            v = {"pos": u16(d, 0), "speed": sgn(u16(d, 2), 15), "load_pct": sgn(u16(d, 4), 10) / 10,
                 "volt": d[6] / 10, "temp": d[7], "status": d[9], "moving": d[10],
                 "ma": abs(sgn(u16(d, 13), 15)) * 6.5, "err": err}
            if v["pos"] > 4095 or not 4 <= v["volt"] <= 15 or v["temp"] > 100 or abs(v["load_pct"]) > 100:
                res = "implausible"
        vals = {k: v[k] for k in ("pos", "speed", "load_pct", "volt", "temp", "status", "moving", "ma")} if v else {}
        self.log.row(id=i, op="read", result=res, lat_ms=f"{lat:.2f}",
                     err=(v["err"] if v and v["err"] else ""), raw=raw.hex() if res != "ok" else "", **vals)
        return (v if res == "ok" else None), res, lat

    def write(self, i, addr, val, size):
        data = [val & 0xFF] if size == 1 else [val & 0xFF, (val >> 8) & 0xFF]
        res, err, _, raw, lat = self.txrx(i, INST_WRITE, [addr, *data], 0)
        self.log.row(id=i, op=f"write@{addr}", result=res, lat_ms=f"{lat:.2f}", err=err or "",
                     goal=val if addr == ADDR_GOAL else "", raw=raw.hex() if res != "ok" else "")
        return res == "ok"

    def ping(self, i):
        res, err, _, raw, lat = self.txrx(i, INST_PING, [], 0)
        self.log.row(id=i, op="ping", result=res, lat_ms=f"{lat:.2f}", err=err or "",
                     raw=raw.hex() if res != "ok" else "")
        return res == "ok"

    def read(self, i, addr, n):
        res, err, data, raw, lat = self.txrx(i, INST_READ, [addr, n], n)
        self.log.row(id=i, op=f"read@{addr}", result=res, lat_ms=f"{lat:.2f}", err=err or "",
                     raw=raw.hex() if res != "ok" else "")
        return data if res == "ok" else None

    def uart_delta(self):
        ic = icount(self.ser.fileno())
        if ic is None or self.ic_last is None:
            return {}
        d = {k: ic[k] - self.ic_last[k] for k in ("frame", "overrun", "parity", "brk", "buf_overrun")}
        self.ic_last = ic
        d = {k: v for k, v in d.items() if v}
        if d:
            self.log.row(op="uart_err", result=" ".join(f"{k}+{v}" for k, v in d.items()))
        return d


def open_bus(port, log):
    """Open port; if another process has it too, give motor_dashboard.py (which lets go within 0.5 s of
    seeing another process on its port) up to 2 s to leave. Exits if something else keeps it."""
    bus = Bus(port, log)
    others = port_holders(port)
    if others:
        print(f"{port} is also open in: {others} -- waiting for it to let go ...")
        t0 = time.time()
        while others and time.time() - t0 < 2.0:
            time.sleep(0.1)
            others = port_holders(port)
        if others:
            bus.close()
            sys.exit(f"{port} still open in {others}: close it first (two programs on one bus garble each other)")
        time.sleep(0.1)
    bus.ser.reset_input_buffer()
    return bus


def find_port(log):
    """The right-arm/wheel bus: the port answering wheel id 9, else the one with arm id 1 but no head (7/8)."""
    seen = {}
    for p in sorted(glob.glob("/dev/ttyACM*")):
        b = open_bus(p, log)
        seen[p] = {i for i in (1, 7, 8, 9) if any(b.ping(i) for _ in range(3))}
        b.close()
    for p, ids in seen.items():
        if 9 in ids:
            return p
    no_head = [p for p, ids in seen.items() if 1 in ids and not ids & {7, 8}]
    if len(no_head) == 1:
        print(f"no port answers wheel id 9 (wheels unplugged/off?); using {no_head[0]}: arm ids, no head ids")
        return no_head[0]
    sys.exit(f"can't tell which port is the right-arm bus ({ {p: sorted(i) for p, i in seen.items()} }) -- pass --port")


def read_info(bus, ids):
    info = {}
    for i in ids:
        for _ in range(3):
            d = bus.read(i, 0, 56)
            if d:
                break
        if not d:
            info[i] = None
            continue
        row = {}
        for name, addr, size in EEPROM_FIELDS:
            v = d[addr] if size == 1 else u16(d, addr)
            row[name] = sgn(v, 11) if name == "homing_offset" else v
        info[i] = row
    return info


def print_info(info, arm_ids, full):
    ids = [i for i in info if info[i]]
    unread = [i for i in info if not info[i]]
    rows = []
    for name, _, _ in EEPROM_FIELDS:
        vals = [info[i][name] for i in ids]
        arm_vals = {info[i][name] for i in ids if i in arm_ids}
        differs = len(arm_vals) > 1 and name not in PER_MOTOR
        if full or differs:
            rows.append(("*" if differs else " ") + f" {name:<17}" + "".join(f"{v:>7}" for v in vals))
    head = "   " + " " * 17 + "".join(f"{'id' + str(i):>7}" for i in ids)
    if full:
        print("\nservo settings (* = differs between arm servos; volt in 0.1 V):")
        print(head + "\n" + "\n".join(rows))
    elif rows:
        print("\nsettings that differ between arm servos (full table: --info / info.json):")
        print(head + "\n" + "\n".join(rows))
    else:
        print("\nservo settings: arm servos all configured alike (full table: --info / info.json)")
    if unread:
        print(f"  couldn't read settings of ids {unread}")


def poll(bus, ids, seconds, label, each_cycle=None, live=None, stop_when_down=True):
    """Poll ids for `seconds`. each_cycle() may command motors and return {id: goal}.
    live: ids to show in a line every 0.5 s (None = no live lines). Returns (ok, report dict)."""
    bus.log.phase = label
    t0 = time.time()
    st = {i: {"ma": 0.0, "load": 0.0, "temp": 0, "vmin": 99.0, "flags": 0, "err": 0, "fails": Counter(),
              "lat": [], "glitch": 0} for i in ids}
    last, goals, uart = {}, {}, Counter()
    streak = cycles = 0
    hot = first = None
    win, win_uart, t_line = {}, Counter(), t0 + 0.5
    while time.time() - t0 < seconds and not hot:
        if each_cycle:
            goals = each_cycle() or {}
        cycle_fail = 0
        for i in ids:
            v, res, lat = bus.live(i)
            s = st[i]
            if v is None:
                s["fails"][res] += 1
                cycle_fail += 1
                win[i] = win.get(i, "") + TAG.get(res, "?")
                if first is None:
                    first = {"t": time.time() - t0, "id": i, "res": res, "goals": dict(goals),
                             "moving": {m: last.get(m) for m in goals}, "holders": port_holders(bus.port)}
                continue
            prev = last.get(i)
            last[i] = v
            s["lat"].append(lat)
            s["ma"], s["load"] = max(s["ma"], v["ma"]), max(s["load"], abs(v["load_pct"]))
            if prev:  # temp/volt only count when two reads in a row agree (single-sample sensor blips)
                if abs(v["temp"] - prev["temp"]) > 4 or abs(v["volt"] - prev["volt"]) > 0.4:
                    s["glitch"] += 1
                temp, volt = min(v["temp"], prev["temp"]), max(v["volt"], prev["volt"])
                s["temp"], s["vmin"] = max(s["temp"], temp), min(s["vmin"], volt)
                if temp >= MAX_TEMP_C and not hot:
                    hot = f"id {i} reached {temp} C after {time.time() - t0:.1f} s"
            s["flags"] |= v["status"]
            s["err"] |= v["err"] or 0
        d = bus.uart_delta()
        uart.update(d)
        win_uart.update(d)
        cycles += 1
        streak = streak + 1 if cycle_fail == len(ids) else 0
        if live is not None and time.time() >= t_line:
            parts = [f"  {time.time() - t0:5.1f}s"]
            for m in live:
                lv = last.get(m)
                g = f"->{goals[m]}" if m in goals else ""
                parts.append(f"id{m} {lv['pos']}{g} {lv['ma']:.0f}mA {lv['load_pct']:+.0f}%" if lv and goals
                             else f"{lv['pos'] if lv else '----'}")
            if win or win_uart:
                fails = "  ".join(f"id{i}:{t[:6]}" for i, t in sorted(win.items()))
                ut = " ".join(f"{k}+{v}" for k, v in win_uart.items())
                parts.append(f"FAIL {fails} {('uart ' + ut) if ut else ''}\a")
            else:
                parts.append(".")
            print("  ".join(parts))
            win, win_uart, t_line = {}, Counter(), t_line + 0.5
        if stop_when_down and streak >= 3:  # nobody answered 3 cycles in a row: bus is down
            break
        time.sleep(0.01)
    total_fail = sum(sum(s["fails"].values()) for s in st.values())
    ok = not hot and streak < 3 and total_fail <= max(1, cycles * len(ids) // 100)  # ~1% stray misses ok
    print(f"  [{label}] {cycles} cycles in {time.time() - t0:.1f} s, {'OK' if ok else 'BUS FAILED'}")
    for i in ids:
        s = st[i]
        lat = sorted(s["lat"])
        lt = f"{lat[len(lat) // 2]:.1f}/{lat[-1]:.1f}" if lat else "-"
        ftxt = ", ".join(f"{k} x{v}" for k, v in s["fails"].most_common()) or "none"
        print(f"    id {i:>2}: peak {s['ma']:5.0f} mA {s['load']:3.0f}%  max {s['temp']:>2} C  min {s['vmin']:4.1f} V  "
              f"status {bits(s['flags'], STATUS):<8} err {bits(s['err'], ERRBITS):<8} lat {lt:>9} ms  "
              f"glitch {s['glitch']:<3} fail {ftxt}")
    if uart:
        print("    usb adapter counters: " + ", ".join(f"{k} +{v}" for k, v in uart.items()))
    if hot:
        print(f"    !! TOO HOT: {hot} -- stopped (limit {MAX_TEMP_C} C)")
    if first:
        mv = "; ".join(f"id {m} at {lv['pos'] if lv else '?'} (goal {first['goals'][m]}, "
                       f"{lv['ma'] if lv else 0:.0f} mA, load {lv['load_pct'] if lv else 0:+.0f}%)"
                       for m, lv in first["moving"].items())
        print(f"    first failure {first['t']:.2f} s in: id {first['id']} ({first['res']})"
              f"{'; moving ' + mv if mv else ''}; other processes on port: {first['holders'] or 'none'}")
    return ok, {"label": label, "ok": ok, "stats": st, "uart": uart, "first": first}


def hints(report):
    tot = Counter()
    for s in report["stats"].values():
        tot.update(s["fails"])
    if not tot:
        return
    worst = max(report["stats"], key=lambda i: sum(report["stats"][i]["fails"].values()))
    corrupt = tot["checksum"] + tot["garbage"] + tot["short"] + tot["implausible"] + tot["badlen"]
    out = [f"failure mix: {dict(tot)}; most failures on id {worst}"]
    if tot["low"]:
        out.append("replies were mostly 0x00 bytes: the data line was held LOW (short to GND or a stuck "
                   "transmitter), not random noise")
    if corrupt > tot["timeout"]:
        out.append("mostly CORRUPTED replies (bits wrong / cut off): disturbance or a bad contact on the data "
                   "line while replies were in flight")
    elif tot["timeout"]:
        out.append("mostly NO reply: servos didn't hear the request or couldn't answer (line dead/stuck, or "
                   "servos resetting)")
    if tot["wrong_id"]:
        out.append("a reply came from the WRONG id: two servos answering at once (duplicate id / delayed reply)")
    u = report["uart"]
    if u.get("frame") or u.get("brk"):
        out.append(f"the USB adapter saw framing errors {u.get('frame', 0)} / breaks {u.get('brk', 0)}: the "
                   "line level itself was disturbed")
    s_err = 0
    for s in report["stats"].values():
        s_err |= s["err"] | s["flags"]
    if s_err:
        out.append(f"servos reported error bits: {bits(s_err, ERRBITS)} -- protection was involved")
    print("  hints (interpretation, not proof):\n    - " + "\n    - ".join(out))


def postmortem(bus, ids, torqued, window=5.0):
    """Right after a failure: who answers again, how soon, and did they keep torque (= kept power)?"""
    bus.log.phase = "postmortem"
    print(f"\npost-mortem: pinging {ids} for {window:g} s ...")
    t0, back = time.time(), {}
    while time.time() - t0 < window and len(back) < len(ids):
        for i in ids:
            if i not in back and bus.ping(i):
                back[i] = time.time() - t0
        time.sleep(0.02)
    torque = {}
    for i in back:
        d = bus.read(i, ADDR_TORQUE, 1)
        torque[i] = d[0] if d else None
    for i in ids:
        if i not in back:
            print(f"    id {i:>2}: no answer in {window:g} s")
            continue
        v, _, _ = bus.live(i)
        extra = f"  {v['volt']:4.1f} V  {v['temp']} C  status {bits(v['status'], STATUS)}" if v else ""
        tq = {None: "torque ?", 0: "torque OFF", 1: "torque on"}.get(torque[i], f"torque={torque[i]}")
        print(f"    id {i:>2}: answers after {back[i]:.2f} s  {tq + (' (was on)' if i in torqued else ''):<22}{extra}")
    lost = [i for i in torqued if torque.get(i) == 0]
    kept = [i for i in torqued if torque.get(i) == 1]
    if torqued and len(lost) == len(torqued):
        print("=> every torqued servo came back with torque OFF: they rebooted -> the servos LOST POWER "
              "(supply cut / brownout on this board), not just the data line.")
        return "post-mortem: servos LOST POWER"
    elif lost:
        print(f"=> only {lost} came back with torque OFF ({kept} kept it): those servos rebooted or tripped "
              "their own overload protection. Suspect them / their cable, not the supply.")
        return f"post-mortem: only {lost} rebooted/tripped"
    elif kept and len(back) == len(ids):
        print("=> every servo kept torque: power stayed up, only replies were lost/garbled. "
              "Points at the data line (cable, connector, a servo jamming the bus), not the supply.")
        return "post-mortem: power kept, data lost"
    else:
        print("=> inconclusive (some ids never answered) -- did the arm go limp (no power) or stay stiff?")
        return f"post-mortem: inconclusive, {sorted(set(ids) - set(back))} silent {window:g} s"


def kernel_log(since, path):
    try:
        out = subprocess.run(["journalctl", "-k", "--since", f"@{int(since) - 1}", "--no-pager", "-o",
                              "short-precise"], capture_output=True, text=True, timeout=10).stdout
    except Exception as e:
        out = f"(journalctl failed: {e})"
    path.write_text(out)
    return [ln for ln in out.splitlines() if re.search(r"usb|acm|tty|over-?current|1a86", ln, re.I)]


def main():
    global MAX_TEMP_C
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--ids", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6], help="arm ids, in torque-on order")
    ap.add_argument("--hold", type=float, default=4.0, help="seconds to watch after each step (--watch: total)")
    ap.add_argument("--info", action="store_true", help="read-only: print every servo's settings and exit")
    ap.add_argument("--watch", action="store_true", help="torque off, just watch the bus (move arm by hand)")
    ap.add_argument("--with-wheels", action="store_true", help="finally stream Goal_Velocity=0 to ids 9/10")
    ap.add_argument("--wiggle", type=int, nargs="+", help="finally move these motors (in turn) while watching")
    ap.add_argument("--together", action="store_true", help="move all --wiggle motors at once")
    ap.add_argument("--amp", type=int, default=300, help="move distance in ticks (300 ~ 26 deg)")
    ap.add_argument("--period", type=float, default=4.0, help="seconds per out-and-back move")
    ap.add_argument("--max-temp", type=int, default=MAX_TEMP_C, help="abort when a motor reaches this (C)")
    ap.add_argument("--note", default="", help="free text saved with the logs (what you changed / did)")
    ap.add_argument("--log-dir", help="root folder for run logs (default: debug_logs/ in the lerobot checkout)")
    args = ap.parse_args()
    MAX_TEMP_C = args.max_temp
    if args.wiggle and not set(args.wiggle) <= set(args.ids):
        sys.exit("--wiggle ids must be among --ids (they need torque on)")

    if args.log_dir:
        os.environ["XLEROBOT_DEBUG_DIR"] = args.log_dir
    from lerobot.robots.xlerobot.debug_logs import start_session

    session = start_session(note=args.note)
    run_dir = session.dir
    log = EventLog(run_dir / "events.csv")
    t_start = time.time()
    print(f"{datetime.now():%Y-%m-%d %H:%M:%S}  {' '.join(sys.argv[1:])}" + (f"\nnote: {args.note}" if args.note else ""))

    port = args.port or find_port(log)
    bus = open_bus(port, log)
    log.phase = "scan"
    present = [i for i in [*dict.fromkeys([*args.ids, 9, 10])] if any(bus.ping(i) for _ in range(3))]
    print(f"{port} ({by_id(port)}): answering ids {present}; usb error counters "
          f"{'available' if bus.ic_last is not None else 'NOT available'}")
    log.phase = "info"
    info = read_info(bus, present)
    (run_dir / "info.json").write_text(json.dumps(info, indent=1))
    (run_dir / "port.json").write_text(json.dumps({"argv": sys.argv, "note": args.note, "port": port,
                                                   "by_id": by_id(port), "present": present,
                                                   "start": datetime.now().isoformat()}, indent=1))
    print_info(info, set(args.ids), full=args.info)

    enabled, culprit, hold_pos, reports = [], None, {}, []
    missing = [i for i in args.ids if i not in present]
    try:
        if args.info:
            return
        if args.watch:
            arm = [i for i in present if i in args.ids]
            print(f"\nwatching {present} with torque OFF for {args.hold:g} s -- move the arm by hand, flex the "
                  f"cables. Columns: time, positions of ids {arm}, then '.' or FAIL id:<classes> "
                  f"({', '.join(f'{v}={k}' for k, v in TAG.items())})")
            ok, rep = poll(bus, present, args.hold, "watch", live=arm, stop_when_down=False)
            hints(rep)
            nfail = sum(sum(st["fails"].values()) for st in rep["stats"].values())
            session.outcome = f"watch {'OK' if ok else 'FAILED'}, {nfail} failed reads"
            return
        if missing:
            print(f"ids {missing} don't answer even with torque off -- check wiring/power first")
            return
        print("\nbaseline, all torque off:")
        ok, rep = poll(bus, present, args.hold, "baseline")
        if not ok:
            hints(rep)
            print("\n=> bus fails with NO torque on: a comms/wiring fault, not load. Check the servo cables.")
            return
        for i in args.ids:
            log.phase = f"enable {i}"
            v, res, _ = bus.live(i)
            if v is None:
                culprit = i
                print(f"\ncan't read id {i} before enabling it ({res})")
                break
            bus.write(i, ADDR_GOAL, v["pos"], 2)  # hold where it is
            hold_pos[i] = v["pos"]
            if not bus.write(i, ADDR_TORQUE, 1, 1):
                print(f"  (torque-on write to id {i} got no clean reply)")
            enabled.append(i)
            print(f"\ntorque ON: id {i} (holding pos {v['pos']}), torque on so far: {enabled}")
            ok, rep = poll(bus, present, args.hold, f"hold {i}")
            if not ok:
                reports.append(rep)
                culprit = i
                break
        if culprit is None and args.with_wheels:
            print("\nstreaming Goal_Velocity=0 to wheels 9/10 like teleop does:")

            def wheels():
                for w in (9, 10):
                    bus.write(w, ADDR_GOAL_VEL, 0, 2)

            ok, rep = poll(bus, present, args.hold, "wheels", wheels)
            if not ok:
                reports.append(rep)
                culprit = "wheels"
        if culprit is None and args.wiggle:
            for movers in [args.wiggle] if args.together else [[w] for w in args.wiggle]:
                t0 = time.time()
                # One-sided, toward mid-range: a joint resting on its end stop never gets driven into it.
                sign = {w: (1 if hold_pos[w] < MID else -1) for w in movers}

                def swing(movers=movers, t0=t0, sign=sign):
                    k = args.amp * (1 - math.cos(2 * math.pi * (time.time() - t0) / args.period)) / 2
                    goals = {w: int(hold_pos[w] + sign[w] * k) for w in movers}
                    for w, g in goals.items():
                        bus.write(w, ADDR_GOAL, g, 2)
                    return goals

                desc = ", ".join(f"id {w} {hold_pos[w]}->{hold_pos[w] + sign[w] * args.amp}" for w in movers)
                print(f"\nmoving {desc} and back every {args.period:g} s, for {args.hold:g} s:")
                ok, rep = poll(bus, present, args.hold, f"move {movers}", swing, live=movers)
                if not ok:
                    reports.append(rep)
                    culprit = f"wiggle {movers}"
                    break
                for w in movers:
                    bus.write(w, ADDR_GOAL, hold_pos[w], 2)
                time.sleep(1.0)
    except KeyboardInterrupt:
        print("\ninterrupted")
        session.outcome = "interrupted"
    finally:
        pm = ""
        if culprit is not None:
            for rep in reports:
                hints(rep)
            pm = postmortem(bus, present, enabled)
        log.phase = "shutdown"
        for i in reversed(enabled):
            for _ in range(5):
                if bus.write(i, ADDR_TORQUE, 0, 1):
                    break
                time.sleep(0.05)
            else:
                print(f"  !! couldn't switch torque off on id {i} -- power-cycle the board")
        bus.close()
        log.close()
        kl = kernel_log(t_start, run_dir / "kernel.log")
        print("\nkernel USB/serial messages during the run: " + ("none" if not kl else "\n  " + "\n  ".join(kl)))

        print()
        if args.info:
            session.outcome = "info"
        elif args.watch:
            pass
        elif culprit is None and enabled:
            session.outcome = f"no failure, held {enabled}" + (f", moved {args.wiggle}" if args.wiggle else "")
            print(f"=> all of {enabled} held torque without the bus failing. The fault needs motion or "
                  f"another bus's activity -- try --wiggle, or test longer with --hold 30.")
        elif isinstance(culprit, str) and culprit.startswith("wiggle"):
            session.outcome = f"FAILED moving {culprit[7:]}; {pm}"
            print(f"=> this bus failed while {culprit[7:]} was moving (held torque was fine). Repeat with just "
                  f"that id to confirm; if every id fails as soon as it moves, suspect the supply, not a servo.")
        elif culprit == "wheels":
            session.outcome = f"FAILED on wheel writes; {pm}"
            print("=> bus failed while writing wheel velocities: check wheel servos 9/10 and their cables.")
        elif culprit is not None:
            session.outcome = f"FAILED after torque-on of id {culprit}; {pm}"
            print(f"=> bus failed right after torque-on of id {culprit}. Suspect that servo or the cable "
                  f"into/out of it. Retry with --ids {culprit} alone to confirm, then swap that servo/cable.")
        print(f"logs: {run_dir.resolve()}")


if __name__ == "__main__":
    main()
