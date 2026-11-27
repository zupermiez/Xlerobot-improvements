"""
Read-only live dashboard for every XLeRobot motor, as low-level as it gets:
the full STS3215 register block (EPROM config + live SRAM) of every servo,
decoded, plus per-motor bus statistics (response rate, timeouts, corrupt
packets, latency, servo error byte) and the system bits that break things
(USB boards, which process owns each port, Joy-Cons, hid-nintendo).

Safe to leave running all the time: it never writes a motor register, and it
releases a bus as soon as another process (teleop, calibration, ...) opens that
serial port, showing the last readings until the port is free again. Only one
program may talk on a bus at a time, so starting teleop while this is polling
can, rarely, cost teleop one garbled first read - press `p` first to release
both buses if you want to be strict.

Keys: up/down or j/k select motor | x raw hex dump | p pause/release buses
      s rescan IDs 0-20 for unexpected motors | q quit

Run: conda activate lerobot && python examples/motor_dashboard.py
     [--robot xlerobot_2wheels|xlerobot] [--calib-id ID] [--port1 ..] [--port2 ..]
     [--once]   (print one snapshot and exit)
"""

import argparse
import glob
import json
import os
import re
import select
import shutil
import sys
import termios
import time
import tty
from pathlib import Path

import scservo_sdk as scs

ROOT = Path(__file__).resolve().parents[1]
BAUD = 1_000_000
BLOCK = 87  # registers 0..86 = whole STS3215 control table
POLL_S = 0.2
HOLDER_CHECK_S = 0.5
EXTRA_SCAN_IDS = range(0, 21)
DEFAULT_CALIB = {"xlerobot_2wheels": "my_xlerobot_2wheels_lab", "xlerobot": "my_xlerobot"}

BAUDS = {0: "1M", 1: "500k", 2: "250k", 3: "128k", 4: "115200", 5: "76800", 6: "57600", 7: "38400"}
MODES = {0: "pos", 1: "vel", 2: "pwm", 3: "step"}
STATUS_BITS = ["volt", "sensor", "temp", "current", "angle", "overload", "b6", "b7"]
COMM = {
    scs.COMM_SUCCESS: "ok", scs.COMM_PORT_BUSY: "port busy", scs.COMM_TX_FAIL: "tx fail",
    scs.COMM_RX_FAIL: "rx fail", scs.COMM_TX_ERROR: "tx error", scs.COMM_RX_WAITING: "rx waiting",
    scs.COMM_RX_TIMEOUT: "timeout", scs.COMM_RX_CORRUPT: "corrupt", scs.COMM_NOT_AVAILABLE: "n/a",
}

C = {"g": "\x1b[32m", "y": "\x1b[33m", "r": "\x1b[31m", "c": "\x1b[36m", "m": "\x1b[35m",
     "b": "\x1b[1m", "d": "\x1b[2m", "i": "\x1b[7m", "x": "\x1b[0m"}
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def col(s, *codes):
    return "".join(C[c] for c in codes) + str(s) + C["x"]


def vlen(s):
    return len(ANSI.sub("", s))


def pad(s, n):
    return s + " " * max(0, n - vlen(s))


# ---------------------------------------------------------------- robot layout


def robot_layout(robot):
    """Bus ports + motors straight from the robot's source, so it can't drift."""
    d = ROOT / "src/lerobot/robots" / robot
    cfg = (d / f"config_{robot}.py").read_text()
    ports = [re.search(rf"^\s*{p}\s*:\s*str\s*=\s*\"([^\"]+)\"", cfg, re.M) for p in ("port1", "port2")]
    src = (d / f"{robot}.py").read_text()
    blocks = re.findall(r"motors\s*=\s*\{(.*?)\n\s*\}", src, re.S)
    buses = []
    for i, blk in enumerate(blocks[:2]):
        motors = [(int(mid), name) for name, mid in re.findall(r"\"(\w+)\"\s*:\s*Motor\(\s*(\d+)", blk)]
        buses.append({"name": f"bus{i + 1}", "port": ports[i].group(1) if ports[i] else f"/dev/ttyACM{i}",
                      "motors": motors})
    return buses


def group_of(name):
    for key, label in (("left_arm", "LEFT ARM"), ("right_arm", "RIGHT ARM"), ("head", "HEAD"), ("base", "BASE")):
        if name.startswith(key):
            return label
    return "OTHER"


def short(name):
    return re.sub(r"^(left_arm_|right_arm_|base_|head_)", "", name)


# ---------------------------------------------------------------- register decoding


def u16(b, a):
    return b[a] | (b[a + 1] << 8)


def sm(v, bit):  # Feetech sign-magnitude
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def decode(b):
    return {
        "fw": f"{b[0]}.{b[1]}", "model": u16(b, 3), "id": b[5], "baud": BAUDS.get(b[6], b[6]),
        "ret_delay": b[7] * 2, "resp_level": b[8], "min_lim": u16(b, 9), "max_lim": u16(b, 11),
        "max_temp": b[13], "max_v": b[14] / 10, "min_v": b[15] / 10, "max_torque": u16(b, 16) / 10,
        "phase": b[18], "unload": b[19], "led_alarm": b[20], "P": b[21], "D": b[22], "I": b[23],
        "min_start": u16(b, 24), "cw_dead": b[26], "ccw_dead": b[27], "prot_current": u16(b, 28) * 6.5,
        "ang_res": b[30], "offset": sm(u16(b, 31), 11), "mode": b[33], "prot_torque": b[34],
        "prot_time": b[35] * 10, "overload_torque": b[36], "vel_P": b[37], "oc_time": b[38] * 10,
        "vel_I": b[39],
        "torque": b[40], "accel": b[41], "goal": sm(u16(b, 42), 15), "goal_time": u16(b, 44),
        "goal_vel": sm(u16(b, 46), 15), "torque_lim": u16(b, 48) / 10, "lock": b[55],
        "pos": sm(u16(b, 56), 15), "vel": sm(u16(b, 58), 15), "load": sm(u16(b, 60), 10) / 10,
        "volt": b[62] / 10, "temp": b[63], "status": b[65], "moving": b[66],
        "current": sm(u16(b, 69), 15) * 6.5, "goal2": u16(b, 71),
        "mv_thresh": b[80], "dts": b[81], "vel_unit": b[82], "hts": b[83], "max_vel": b[84],
        "max_acc": b[85], "acc_mult": b[86],
    }


def status_str(s):
    return ",".join(n for i, n in enumerate(STATUS_BITS) if s & (1 << i))


# ---------------------------------------------------------------- system probes


def by_id(port):
    real = os.path.realpath(port)
    for p in glob.glob("/dev/serial/by-id/*"):
        if os.path.realpath(p) == real:
            return os.path.basename(p).replace("usb-", "").replace("-if00", "")
    return None


def port_holders(port):
    real = os.path.realpath(port)
    me = os.getpid()
    out = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            for fd in os.scandir(f"/proc/{pid}/fd"):
                if os.readlink(fd.path) == real:
                    cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode().strip()
                    out.append((int(pid), cmd))
                    break
        except OSError:
            continue
    return out


def joycons():
    names = []
    for f in glob.glob("/sys/class/hidraw/*/device/uevent"):
        try:
            m = re.search(r"HID_NAME=(Joy-Con \([LR]\))", open(f).read())
        except OSError:
            continue
        if m:
            names.append(m.group(1))
    return sorted(names)


# ---------------------------------------------------------------- bus + motor state


class Motor:
    def __init__(self, bus, mid, name, calib):
        self.bus, self.id, self.name = bus, mid, name
        self.group = group_of(name) if name else "UNEXPECTED"
        self.cal = calib.get(name) if name else None
        self.raw = None
        self.r = None
        self.at = None
        self.ok = self.fail = 0
        self.fails = {}
        self.last_err = ""
        self.servo_err = 0
        self.lat = []
        self.streak = 0  # consecutive failures

    def read(self, ph, pk):
        t = time.perf_counter()
        data, res, err = pk.readTxRx(ph, self.id, 0, BLOCK)
        ms = (time.perf_counter() - t) * 1000
        if res == scs.COMM_SUCCESS and len(data) == BLOCK:
            self.raw, self.r, self.at = data, decode(data), time.time()
            self.ok += 1
            self.streak = 0
            self.servo_err = err
            self.lat = (self.lat + [ms])[-50:]
        else:
            self.fail += 1
            self.streak += 1
            k = COMM.get(res, str(res))
            self.fails[k] = self.fails.get(k, 0) + 1
            self.last_err = f"{k} @ {time.strftime('%H:%M:%S')}"


class Bus:
    def __init__(self, name, port, motors, calib):
        self.name, self.port, self.config_port = name, port, port
        self.layout, self.calib = motors, calib
        self.reset()
        self.ph = None
        self.pk = scs.PacketHandler(0)
        self.state = "closed"
        self.holders = []
        self.last_holder_check = 0.0
        self.last_open_try = 0.0
        self.cycles = []
        self.err = ""

    def reset(self):
        self.motors = [Motor(self, mid, n, self.calib) for mid, n in self.layout]

    def answering(self):
        return {m.id for m in self.motors if m.r is not None and m.streak == 0}

    def close(self):
        if self.ph is not None:
            try:
                self.ph.closePort()
            except Exception:
                pass
        self.ph = None

    def poll(self, paused):
        now = time.time()
        if now - self.last_holder_check > HOLDER_CHECK_S:
            self.last_holder_check = now
            self.holders = port_holders(self.port) if os.path.exists(self.port) else []
        if paused or self.holders or not os.path.exists(self.port):
            self.close()
            self.state = "paused" if paused else ("owned" if self.holders else "missing")
            return
        if self.ph is None:
            if now - self.last_open_try < 2:
                return
            self.last_open_try = now
            ph = scs.PortHandler(self.port)
            try:
                ok = ph.openPort() and ph.setBaudRate(BAUD)
            except Exception as e:
                ok, self.err = False, str(e)
            if not ok:
                self.state = "open failed"
                try:
                    ph.closePort()
                except Exception:
                    pass
                return
            self.ph, self.state, self.err = ph, "live", ""
        try:
            for m in self.motors:
                m.read(self.ph, self.pk)
        except Exception as e:  # unplugged mid-read
            self.err = str(e)
            self.state = "error"
            self.close()
            return
        self.cycles = (self.cycles + [now])[-20:]

    def hz(self):
        if len(self.cycles) < 2 or time.time() - self.cycles[-1] > 1:
            return 0.0
        return (len(self.cycles) - 1) / (self.cycles[-1] - self.cycles[0])

    def scan_extra(self):
        """Ping IDs 0-20 (read-only) to find motors the config doesn't know about."""
        if self.ph is None:
            return
        known = {m.id for m in self.motors}
        for i in EXTRA_SCAN_IDS:
            if i not in known:
                _, res, _ = self.pk.ping(self.ph, i)
                if res == scs.COMM_SUCCESS:
                    self.motors.append(Motor(self, i, None, {}))


def check_swap(buses):
    """USB boards can enumerate in either order. Tell the buses apart by the IDs
    only one of them has (head 7/8 vs wheels 9/10); if each port answers the
    other bus's IDs, swap the ports so every label is right. Returns True on swap."""
    if len(buses) != 2 or not all(b.state == "live" and b.cycles for b in buses):
        return False
    a, b = buses
    ids_a, ids_b = {m for m, _ in a.layout}, {m for m, _ in b.layout}
    only_a, only_b = ids_a - ids_b, ids_b - ids_a
    if not only_a or not only_b:
        return False
    # the extra-ID scan adds the other bus's IDs as UNEXPECTED motors, so answering() sees them
    if not (a.answering() & only_a) and not (b.answering() & only_b) and only_b <= a.answering() and only_a <= b.answering():
        a.port, b.port = b.port, a.port
        a.ph, b.ph = b.ph, a.ph
        for x in buses:
            x.reset()
            x.cycles = []
        return True
    return False


def assign_ports(layout):
    """Before the first frame: ping each bus's unique ids (head 7/8 vs wheels 9/10)
    on both ports and swap the ports if the boards enumerated the other way round,
    so labels are right from the start, whatever /dev/ttyACM order USB picked."""
    if len(layout) != 2:
        return
    a, b = layout
    ids_a, ids_b = {m for m, _ in a["motors"]}, {m for m, _ in b["motors"]}
    only_a, only_b = ids_a - ids_b, ids_b - ids_a

    def found(port):
        ph = scs.PortHandler(port)
        try:
            if not (ph.openPort() and ph.setBaudRate(BAUD)):
                return set()
            pk = scs.PacketHandler(0)
            return {i for i in only_a | only_b if any(pk.ping(ph, i)[1] == scs.COMM_SUCCESS for _ in range(3))}
        except Exception:
            return set()
        finally:
            ph.closePort()

    if port_holders(a["port"]) or port_holders(b["port"]):
        return  # someone else is talking on a bus; check_swap() handles it once free
    on_a, on_b = found(a["port"]), found(b["port"])
    if ((on_a & only_b) or (on_b & only_a)) and not ((on_a & only_a) or (on_b & only_b)):
        a["port"], b["port"] = b["port"], a["port"]


def swap_warning(buses):
    if all(b.port == b.config_port for b in buses):
        return []
    return [col(f" ttyACM order differs from config (normal after a replug) - boards assigned by motor ids: "
                f"{buses[0].name} = {buses[0].port}, {buses[1].name} = {buses[1].port}. Labels are correct; "
                f"teleop does the same at connect (_swap_ports_if_reversed). ", "c")]


# ---------------------------------------------------------------- rendering


def bar(pos, lo, hi, width=12):
    if hi <= lo:
        return col("·" * width, "d")
    f = (pos - lo) / (hi - lo)
    if f < 0 or f > 1:
        return col(("◀" if f < 0 else "") + "OUT OF RANGE"[: width - 1] + ("▶" if f > 1 else ""), "r", "b")
    k = min(width - 1, int(f * width))
    return col("━" * k, "c") + col("●", "b") + col("━" * (width - 1 - k), "d")


def age_str(t):
    if t is None:
        return col("never", "r")
    a = time.time() - t
    return col(f"{a:.1f}s", "g" if a < 1 else ("y" if a < 5 else "r"))


HDR = (f"{'ID':>3} {'joint':<15}{'°C':>3} {'mode':<5}{'torq':<5}{'pos':>5} {'calibrated range':<12} {'deg':>6} "
       f"{'goal':>5} {'vel':>5} {'load%':>6} {'mA':>6} {'V':>5} {'status':<10}{'comm':>14} {'age':>5}")


def motor_row(m, selected):
    r = m.r
    sel = col("▶", "b", "c") if selected else " "
    name = (short(m.name) if m.name else "?")[:14]
    if r is None:
        line = f"{m.id:>3} {name:<15}" + col(f"NO RESPONSE  {m.last_err}", "r", "b")
    else:
        mode = MODES.get(r["mode"], str(r["mode"]))
        torq = col("ON ", "g") if r["torque"] else col("off", "d")
        if r["mode"] != 0:  # wheels: position wraps freely, range is meaningless
            rng, deg = col("continuous".ljust(12), "d"), "     -"
        elif m.cal:
            lo, hi = m.cal["range_min"], m.cal["range_max"]
            rng = bar(r["pos"], lo, hi)
            deg = f"{(r['pos'] - (lo + hi) / 2) * 360 / 4096:+6.1f}" if r["mode"] == 0 else "     -"
        else:
            rng, deg = col("no calib".ljust(12), "d"), f"{r['pos'] * 360 / 4096:6.1f}"
        load = f"{r['load']:+6.1f}"
        load = col(load, "r") if abs(r["load"]) > 80 else col(load, "y") if abs(r["load"]) > 50 else load
        volt = f"{r['volt']:5.1f}"
        volt = col(volt, "r") if not (r["min_v"] <= r["volt"] <= r["max_v"]) or r["volt"] < 10.5 else volt
        temp = f"{r['temp']:>3}"
        temp = col(temp, "r") if r["temp"] >= min(65, r["max_temp"] - 5) else col(temp, "y") if r["temp"] >= 50 else temp
        st = status_str(r["status"] | m.servo_err)
        if st:
            st = col(st[:9].ljust(10), "r", "b")
        elif m.cal and r["offset"] != m.cal["homing_offset"]:
            st = col("calib≠reg".ljust(10), "y", "b")  # offset register differs from calib file
        else:
            st = col("ok".ljust(10), "g")
        line = (f"{m.id:>3} {name:<15}{temp} {mode:<5}{torq}  {r['pos']:>5} {rng} {deg} {r['goal']:>5} {r['vel']:>5} "
                f"{load} {r['current']:>6.0f} {volt} {st}")
    tot = m.ok + m.fail
    rate = 100 * m.ok / tot if tot else 0
    lat = f"{sum(m.lat) / len(m.lat):.1f}ms" if m.lat else "-"
    comm = f"{rate:5.1f}% {lat:>6}"
    comm = col(comm, "r") if m.streak else col(comm, "y") if rate < 99 else col(comm, "d")
    return f"{sel}{pad(line, vlen(HDR) - 21)} {comm} {age_str(m.at):>5}"


def detail(m, raw):
    title = f"{m.group} / {m.name or 'unexpected motor'}  (ID {m.id} on {m.bus.name} {m.bus.port})"
    out = [col(f" {title} ", "i")]
    tot = m.ok + m.fail
    fails = ", ".join(f"{k} {v}" for k, v in m.fails.items()) or "none"
    lat = f"avg {sum(m.lat) / len(m.lat):.2f} / max {max(m.lat):.2f} ms" if m.lat else "-"
    out.append(f"  comm: {m.ok}/{tot} ok   failures: {fails}   latency {lat}   "
               f"servo error byte 0x{m.servo_err:02x}   last err: {m.last_err or '-'}")
    if m.r is None:
        out.append(col("  no data yet", "r"))
        return out
    r = m.r
    cal = (f"calib: offset {m.cal['homing_offset']}  range {m.cal['range_min']}..{m.cal['range_max']}  "
           f"drive_mode {m.cal['drive_mode']}" if m.cal else "calib: none")
    if m.cal and r["offset"] != m.cal["homing_offset"]:
        cal += col(f"   ! register offset {r['offset']} != calib file", "r", "b")
    out.append("  " + cal)
    groups = [
        ("identity / bus", [("firmware", r["fw"]), ("model", r["model"]), ("id", r["id"]), ("baud", r["baud"]),
                            ("return delay us", r["ret_delay"]), ("resp level", r["resp_level"]),
                            ("lock", r["lock"]), ("ang resolution", r["ang_res"]), ("phase", f"0x{r['phase']:02x}")]),
        ("limits / protection", [("pos limits", f"{r['min_lim']}..{r['max_lim']}"), ("max temp °C", r["max_temp"]),
                                 ("volt range", f"{r['min_v']}..{r['max_v']}"), ("max torque %", r["max_torque"]),
                                 ("prot current mA", f"{r['prot_current']:.0f}"), ("prot torque %", r["prot_torque"]),
                                 ("prot time ms", r["prot_time"]), ("overload torq %", r["overload_torque"]),
                                 ("overcurr time ms", r["oc_time"]), ("unload cond", f"0x{r['unload']:02x}"),
                                 ("led alarm", f"0x{r['led_alarm']:02x}")]),
        ("control", [("mode", MODES.get(r["mode"], r["mode"])), ("P / I / D", f"{r['P']} / {r['I']} / {r['D']}"),
                     ("vel P / I", f"{r['vel_P']} / {r['vel_I']}"), ("dead zone cw/ccw", f"{r['cw_dead']}/{r['ccw_dead']}"),
                     ("min startup", r["min_start"]), ("homing offset", r["offset"]), ("accel", r["accel"]),
                     ("torque limit %", r["torque_lim"]), ("max vel / acc", f"{r['max_vel']} / {r['max_acc']}"),
                     ("acc mult", r["acc_mult"]), ("mv thresh", r["mv_thresh"])]),
        ("live", [("torque enable", r["torque"]), ("present pos", r["pos"]), ("goal pos", r["goal"]),
                  ("goal pos 2", r["goal2"]), ("goal time", r["goal_time"]), ("goal vel", r["goal_vel"]),
                  ("present vel", r["vel"]), ("moving", r["moving"]), ("load %", r["load"]),
                  ("current mA", f"{r['current']:.1f}"), ("voltage V", r["volt"]), ("temp °C", r["temp"]),
                  ("status", f"0x{r['status']:02x} {status_str(r['status']) or 'ok'}")]),
    ]
    cols = []
    for title_, kv in groups:
        c = [col(title_, "b", "m")] + [f"{k:<17}{col(v, 'c')}" for k, v in kv]
        cols.append(c)
    h = max(len(c) for c in cols)
    for i in range(h):
        out.append("  " + "".join(pad(c[i] if i < len(c) else "", 34) for c in cols))
    if raw:
        out.append(col("  raw registers (hex, address: bytes)", "b"))
        for a in range(0, BLOCK, 16):
            seg = " ".join(f"{x:02x}" for x in m.raw[a:a + 16])
            out.append(col(f"  {a:3d}: ", "d") + seg)
    return out


def render(buses, sel, paused, raw, width):
    out = [col(" XLeRobot motor dashboard ", "b", "i") + col(
        f"  {time.strftime('%H:%M:%S')}  read-only   ↑↓ select  x raw  p {'resume' if paused else 'pause'}  s scan  q quit", "d")]
    jc = joycons()
    hn = os.path.isdir("/sys/module/hid_nintendo")
    out.append("  joy-cons: " + (col(" ".join(jc), "g") if jc else col("none connected", "y")) +
               "   hid-nintendo: " + (col("loaded", "g") if hn else col("NOT loaded", "r")))
    out += swap_warning(buses)
    motors = []
    for b in buses:
        st = {"live": col(f"LIVE {b.hz():.1f} Hz", "g", "b"), "paused": col("PAUSED (released)", "y", "b"),
              "missing": col("PORT MISSING - USB unplugged / board off?", "r", "b"),
              "open failed": col(f"OPEN FAILED {b.err} (dialout group? permissions?)", "r", "b"),
              "error": col(f"ERROR {b.err}", "r", "b"), "closed": col("connecting...", "d")}.get(b.state, b.state)
        if b.state == "owned":
            st = col("IN USE by " + ", ".join(f"PID {p} {c[:60]}" for p, c in b.holders) + " - showing last data", "y", "b")
        ident = by_id(b.port)
        nresp = sum(1 for m in b.motors if m.r is not None and m.streak == 0)
        out.append("")
        cfg = col(f" (config: {b.config_port})", "r") if b.port != b.config_port else ""
        out.append(col(f" {b.name} ", "b", "i") + f" {b.port}{cfg} " + col(f"[{ident or 'no by-id link'}]", "d") +
                   f"  {st}  " + col(f"{nresp}/{len(b.motors)} responding", "g" if nresp == len(b.motors) else "r"))
        groups = {}
        for m in b.motors:
            groups.setdefault(m.group, []).append(m)
        for g, ms in groups.items():
            out.append(col(f"  {g}", "b", "y" if g != "UNEXPECTED" else "r") + "  " + col(HDR, "d"))
            for m in ms:
                motors.append(m)
                out.append(" " + motor_row(m, len(motors) - 1 == sel))
    out.append("")
    if motors:
        out += detail(motors[min(sel, len(motors) - 1)], raw)
    return [ln if vlen(ln) <= width else ln for ln in out], motors


# ---------------------------------------------------------------- main


def main():
    ap = argparse.ArgumentParser(description="Read-only XLeRobot motor dashboard")
    ap.add_argument("--robot", default="xlerobot_2wheels", choices=["xlerobot_2wheels", "xlerobot"])
    ap.add_argument("--calib-id", default=None)
    ap.add_argument("--port1")
    ap.add_argument("--port2")
    ap.add_argument("--once", action="store_true", help="print one snapshot and exit")
    args = ap.parse_args()

    layout = robot_layout(args.robot)
    if args.port1:
        layout[0]["port"] = args.port1
    if args.port2 and len(layout) > 1:
        layout[1]["port"] = args.port2
    config_ports = [b["port"] for b in layout]
    assign_ports(layout)
    cid = args.calib_id or DEFAULT_CALIB.get(args.robot)
    cpath = Path.home() / f".cache/huggingface/lerobot/calibration/robots/{args.robot}/{cid}.json"
    calib = json.loads(cpath.read_text()) if cpath.exists() else {}
    buses = [Bus(b["name"], b["port"], b["motors"], calib) for b in layout]
    for bus, cp in zip(buses, config_ports):
        bus.config_port = cp  # so the banner still says when the ports were swapped

    if args.once:
        for _ in range(2):  # second pass re-reads with corrected labels if ports were swapped
            for b in buses:
                b.poll(False)
                b.scan_extra()
                b.poll(False)
            if not check_swap(buses):
                break
        for b in buses:
            b.close()
        lines, _ = render(buses, 0, False, True, 10_000)
        print("\n".join(lines))
        return

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    sel, paused, raw = 0, False, False
    sys.stdout.write("\x1b[?1049h\x1b[?25l")
    try:
        tty.setcbreak(fd)
        scanned = False
        while True:
            t0 = time.time()
            for b in buses:
                b.poll(paused)
            if not scanned and all(b.ph is not None for b in buses):
                for b in buses:
                    b.scan_extra()
                scanned = True
            if scanned and check_swap(buses):
                scanned = False  # rescan extras under the corrected labels
            w, h = shutil.get_terminal_size((160, 50))
            lines, motors = render(buses, sel, paused, raw, w)
            sys.stdout.write("\x1b[H" + "\x1b[K\n".join(lines[:h - 1]) + "\x1b[K\x1b[J")
            sys.stdout.flush()
            while True:
                left = POLL_S - (time.time() - t0)
                if left <= 0 or not select.select([sys.stdin], [], [], left)[0]:
                    break
                k = os.read(fd, 8).decode(errors="ignore")
                if k in ("q", "Q", "\x03"):
                    return
                if k in ("\x1b[A", "k"):
                    sel = max(0, sel - 1)
                elif k in ("\x1b[B", "j"):
                    sel = min(len(motors) - 1, sel + 1)
                elif k == "x":
                    raw = not raw
                elif k == "p":
                    paused = not paused
                elif k == "s":
                    for b in buses:
                        b.scan_extra()
                break
    except KeyboardInterrupt:
        pass
    finally:
        for b in buses:
            b.close()
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        sys.stdout.write("\x1b[?25h\x1b[?1049l")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
