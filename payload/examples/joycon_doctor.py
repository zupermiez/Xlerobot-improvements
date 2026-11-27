"""
Joy-Con doctor: fix everything that has ever stopped Joy-Cons connecting on
this setup, then keep trying every connection trick until one left + one right
Joy-Con are streaming input. Exits when done (or on timeout / Ctrl-C) and
leaves nothing running.

Preflight (fixed automatically, may ask for your sudo password once):
  - Bluetooth unblocked (rfkill), bluetoothd running, adapter powered on
  - hid-nintendo kernel module loaded
  - BlueZ ClassicBondedOnly=false in /etc/bluetooth/input.conf
    (Joy-Cons pair without bonding; BlueZ otherwise logs
     "Rejected connection from !bonded device". Skip with --no-bonded-fix.)

Live loop, per Joy-Con:
  - paired but asleep          -> keep sending connect (press any button on it)
  - in pairing mode, unpaired  -> pair (NoInputNoOutput agent) + trust + connect
  - "Permission denied (13)"   -> stale link key: remove + re-pair once it is in
                                  pairing mode (hold SYNC)
  - in pairing mode but won't
    reconnect                  -> remove + re-pair
  - connected                  -> open hidraw, check it streams, set player LED

SYNC button = the tiny round button on the flat rail side (between SL and SR).
Hold it ~2s until the 4 rail LEDs sweep back and forth = pairing mode.

Run: conda activate lerobot && python examples/joycon_doctor.py
"""

import argparse
import glob
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

try:
    import hid
except ImportError:  # still works, just can't verify streaming / set LEDs
    hid = None

INPUT_CONF = "/etc/bluetooth/input.conf"
NINTENDO_VID = 0x057E
RUMBLE_NEUTRAL = bytes([0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40])
HOLD_S = 3.0  # must stream this long to count as working
CONNECT_RETRY_S = 6.0
PAIR_TIMEOUT_S = 20.0
ADV_RECENT_S = 6.0  # seen in scan this recently => it's in pairing mode
ADV_STUCK_S = 10.0  # paired, in pairing mode this long without connecting => re-pair
STALE_AFTER = 2  # this many "Permission denied" => stale link key
LED = {"L": 1, "R": 2}

MAC = r"([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})"
ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|[\x01\x02\r]")

C = {
    "g": "\x1b[32m", "y": "\x1b[33m", "r": "\x1b[31m", "c": "\x1b[36m",
    "b": "\x1b[1m", "d": "\x1b[2m", "x": "\x1b[0m",
}


def col(s, *codes):
    return "".join(C[c] for c in codes) + s + C["x"]


def run(cmd, timeout=10):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout or "") + (p.stderr or "")
    except (subprocess.TimeoutExpired, FileNotFoundError) as e:
        return 1, str(e)


def sudo(cmd, interactive):
    if os.geteuid() == 0:
        return run(cmd, timeout=60)[0] == 0
    if interactive:
        return subprocess.run(["sudo", *cmd]).returncode == 0
    return run(["sudo", "-n", *cmd], timeout=60)[0] == 0


# ---------------------------------------------------------------- preflight


def bonded_only_disabled():
    try:
        txt = open(INPUT_CONF).read()
    except OSError:
        return False
    m = re.search(r"^\s*ClassicBondedOnly\s*=\s*(\w+)", txt, re.M)
    return bool(m and m.group(1).lower() == "false")


def fix_bonded_only(interactive):
    try:
        txt = open(INPUT_CONF).read()
    except OSError:
        txt = "[General]\n"
    if re.search(r"^\s*#?\s*ClassicBondedOnly\s*=.*$", txt, re.M):
        new = re.sub(r"^\s*#?\s*ClassicBondedOnly\s*=.*$", "ClassicBondedOnly=false", txt, count=1, flags=re.M)
    elif re.search(r"^\[General\]", txt, re.M):
        new = re.sub(r"^\[General\].*$", "[General]\nClassicBondedOnly=false", txt, count=1, flags=re.M)
    else:
        new = "[General]\nClassicBondedOnly=false\n" + txt
    sudo(["cp", "-n", INPUT_CONF, INPUT_CONF + ".bak"], interactive)
    p = subprocess.run(
        ["sudo", *([] if interactive else ["-n"]), "tee", INPUT_CONF],
        input=new, text=True, capture_output=True,
    )
    if p.returncode != 0:
        return False
    return sudo(["systemctl", "restart", "bluetooth"], interactive)


def preflight(args):
    """Returns list of (ok, label, detail). Runs before the UI, may prompt for sudo."""
    res = []

    def add(ok, label, detail=""):
        res.append((ok, label, detail))
        mark = col("OK ", "g") if ok else col("!! ", "r")
        print(f"  {mark} {label}" + (col(f"  {detail}", "d") if detail else ""), flush=True)

    print(col("Joy-Con doctor - preflight", "b"))
    if not shutil.which("bluetoothctl"):
        add(False, "bluetoothctl missing", "sudo apt install bluez")
        return res

    rc, out = run(["rfkill", "list", "bluetooth"])
    if "blocked: yes" in out:
        if run(["rfkill", "unblock", "bluetooth"])[0] != 0:
            sudo(["rfkill", "unblock", "bluetooth"], True)
        rc, out = run(["rfkill", "list", "bluetooth"])
        add("Soft blocked: yes" not in out, "Bluetooth unblocked (rfkill)",
            "hard blocked = hardware switch" if "Hard blocked: yes" in out else "fixed")
    else:
        add(True, "Bluetooth not blocked (rfkill)")

    if run(["systemctl", "is-active", "bluetooth"])[1].strip() != "active":
        sudo(["systemctl", "start", "bluetooth"], True)
        time.sleep(2)
        add(run(["systemctl", "is-active", "bluetooth"])[1].strip() == "active", "bluetoothd running", "started")
    else:
        add(True, "bluetoothd running")

    if "Powered: yes" not in run(["bluetoothctl", "show"])[1]:
        run(["bluetoothctl", "power", "on"])
        time.sleep(1)
        add("Powered: yes" in run(["bluetoothctl", "show"])[1], "Adapter powered on", "powered on")
    else:
        add(True, "Adapter powered on")

    if not os.path.isdir("/sys/module/hid_nintendo"):
        sudo(["modprobe", "hid-nintendo"], True)
        ok = os.path.isdir("/sys/module/hid_nintendo")
        add(ok, "hid-nintendo driver loaded", "loaded" if ok else "failed: try sudo dkms autoinstall, then rerun")
    else:
        add(True, "hid-nintendo driver loaded")

    if args.no_bonded_fix:
        add(bonded_only_disabled(), "ClassicBondedOnly=false", "skipped (--no-bonded-fix)")
    elif not bonded_only_disabled():
        ok = fix_bonded_only(True) and bonded_only_disabled()
        time.sleep(2)
        add(ok, "ClassicBondedOnly=false", f"set in {INPUT_CONF}, bluetooth restarted" if ok else "could not edit")
    else:
        add(True, "ClassicBondedOnly=false")

    add(bool(glob.glob("/etc/udev/rules.d/*nitendo*") or glob.glob("/etc/udev/rules.d/*nintendo*")),
        "Joy-Con udev rule installed", "missing: hidraw may need sudo (joycon-robotics make install)")
    if hid is None:
        add(False, "python hid module", "not found: run inside `conda activate lerobot` for stream check + LEDs")
    return res


# ---------------------------------------------------------------- background readers


class BtSession:
    """One long-lived bluetoothctl with a NoInputNoOutput agent and scanning on."""

    def __init__(self, on_line):
        self.on_line = on_line
        self.proc = None
        self.start()

    def start(self):
        self.stop()
        self.proc = subprocess.Popen(
            ["bluetoothctl"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, bufsize=0,
        )
        threading.Thread(target=self._reader, args=(self.proc,), daemon=True).start()
        for c in ("agent off", "agent NoInputNoOutput", "default-agent", "power on", "scan on"):
            self.send(c)

    def send(self, cmd):
        try:
            self.proc.stdin.write((cmd + "\n").encode())
            self.proc.stdin.flush()
        except (OSError, AttributeError):
            pass

    def _reader(self, proc):
        buf = ""
        fd = proc.stdout.fileno()
        while True:
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                return
            if not chunk:
                return
            buf += ANSI_RE.sub("", chunk.decode(errors="replace"))
            *lines, buf = buf.split("\n")
            for ln in lines:
                self.on_line(ln)
            # agent questions end without a newline
            if re.search(r"\(yes/no\):?\s*$", buf):
                self.on_line(buf)
                self.send("yes")
                buf = ""

    def stop(self):
        if self.proc and self.proc.poll() is None:
            self.send("scan off")
            self.send("quit")
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None


class Journal:
    def __init__(self, on_line):
        self.proc = subprocess.Popen(
            ["journalctl", "-u", "bluetooth", "-f", "-n", "0", "-o", "cat"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
        )
        threading.Thread(target=self._reader, args=(on_line,), daemon=True).start()

    def _reader(self, on_line):
        for ln in self.proc.stdout:
            on_line(ln.rstrip())

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()


# ---------------------------------------------------------------- per Joy-Con


class JoyCon:
    def __init__(self, mac, side):
        self.mac, self.side = mac.upper(), side
        self.paired = self.trusted = self.connected = self.hidraw = False
        self.adv_first = self.adv_last = 0.0
        self.perm_denied = 0
        self.asleep = False
        self.last_connect = 0.0
        self.connect_proc = None
        self.state = "waiting"
        self.h = None
        self.open_time = 0.0
        self.stream_start = self.last_report = None
        self.counter = 0
        self.ok = False
        self.drops = 0

    @property
    def advertising(self):
        return time.time() - self.adv_last < ADV_RECENT_S

    def saw_adv(self, now):
        if now - self.adv_last > ADV_RECENT_S * 2:
            self.adv_first = now
        self.adv_last = now

    # --- hidraw stream check (same approach as joycon_connect_test.py)
    def _subcmd(self, cmd, args=b""):
        self.h.write(bytes([0x01, self.counter & 0xF]) + RUMBLE_NEUTRAL + bytes([cmd]) + args)
        self.counter += 1

    def close(self, reason, log):
        if self.h is not None:
            try:
                self.h.close()
            except Exception:
                pass
            self.h = None
            if self.stream_start is not None:
                self.drops += 1
                log(f"{self.side} {self.mac} dropped: {reason}", "y")
        self.stream_start = self.last_report = None
        self.ok = False

    def poll_stream(self, log):
        now = time.time()
        if hid is None:  # can't verify, trust hidraw presence
            if self.stream_start is None:
                self.stream_start = now
            self.ok = now - self.stream_start >= HOLD_S
            return
        if self.h is None:
            for d in hid.enumerate(NINTENDO_VID):
                if norm(d.get("serial_number")) == norm(self.mac):
                    try:
                        self.h, self.open_time = hid_open(d["path"]), now
                        self._subcmd(0x03, b"\x30")  # full input report mode
                        time.sleep(0.03)
                        self._subcmd(0x30, bytes([1 << (LED[self.side] - 1)]))  # player LED
                        log(f"{self.side} {self.mac} hidraw opened, LED {LED[self.side]} set", "c")
                    except Exception as e:
                        self.close(f"open failed: {e}", log)
                        self.state = f"hidraw open failed: {e}"
                    break
            return
        got = False
        try:
            while self.h.read(64):
                got = True
        except Exception as e:
            self.close(f"read error: {e}", log)
            return
        if got:
            self.last_report = now
            if self.stream_start is None:
                self.stream_start = now
        elif self.last_report is None and now - self.open_time > 3:
            self.close("no input reports", log)
        elif self.last_report and now - self.last_report > 1.0:
            self.close("input stopped", log)
        if self.stream_start and not self.ok and now - self.stream_start >= HOLD_S:
            self.ok = True
            log(f"{self.side} {self.mac} STREAMING - working", "g")


def norm(s):
    return re.sub(r"[^0-9a-f]", "", (s or "").lower())


def hid_open(path):
    """Open a hidraw path non-blocking with either python hid binding: the
    cython `hidapi` (hid.device) or the ctypes `hid` package (hid.Device),
    whichever owns the `hid` name in this env."""
    if hasattr(hid, "device"):
        h = hid.device()
        h.open_path(path)
        h.set_nonblocking(True)
    else:
        h = hid.Device(path=path)
        h.nonblocking = True
    return h


# ---------------------------------------------------------------- doctor


class Doctor:
    def __init__(self, args, checks):
        self.args = args
        self.checks = checks
        self.jcs = {}  # MAC -> JoyCon
        self.adv = {}  # MAC -> last time seen in scan (may not be a known Joy-Con yet)
        self.logs = []
        self.lock = threading.Lock()
        self.events = []
        self.pairing = None  # (mac, started)
        self.bonded_rejects = 0
        self.t0 = time.time()
        self.last_refresh = 0.0
        self.done_at = None
        self.bt = BtSession(self._bt_line)
        self.journal = Journal(self._journal_line)

    def log(self, msg, c="x"):
        self.logs.append((time.strftime("%H:%M:%S"), msg, c))
        self.logs = self.logs[-12:]

    # called from reader threads -> queue for the main loop
    def _bt_line(self, ln):
        with self.lock:
            self.events.append(("bt", ln))

    def _journal_line(self, ln):
        with self.lock:
            self.events.append(("j", ln))

    def handle_events(self):
        with self.lock:
            evs, self.events = self.events, []
        now = time.time()
        for kind, ln in evs:
            if kind == "bt":
                m = re.search(r"\[(?:NEW|CHG)\] Device " + MAC + r"(?: (RSSI|Name|Alias)|\s+Joy-Con)", ln)
                if m and ("NEW" in ln or m.group(2) == "RSSI"):
                    self.adv[m.group(1).upper()] = now
                m = re.search(r"\[CHG\] Device " + MAC + r" (Paired|Connected|Trusted): (yes|no)", ln)
                if m and m.group(1).upper() in self.jcs:
                    j = self.jcs[m.group(1).upper()]
                    setattr(j, m.group(2).lower(), m.group(3) == "yes")
                    if m.group(2) == "Paired" and m.group(3) == "yes":
                        self._paired_ok(j)
                if "Pairing successful" in ln and self.pairing:
                    j = self.jcs.get(self.pairing[0])
                    if j:
                        self._paired_ok(j)
                m = re.search(r"Failed to pair: (\S+)", ln)
                if m and self.pairing:
                    self.log(f"pair {self.pairing[0]} failed ({m.group(1)}) - keep holding SYNC", "y")
                    self.pairing = None
                if "(yes/no)" in ln:
                    self.log("agent prompt answered yes", "d")
            else:
                m = re.search(r"connect to " + MAC + r": (.+?) \((\d+)\)", ln)
                if m and m.group(1).upper() in self.jcs:
                    j = self.jcs[m.group(1).upper()]
                    if m.group(3) == "13":
                        j.perm_denied += 1
                        if j.perm_denied == STALE_AFTER:
                            self.log(f"{j.side} {j.mac}: Permission denied x{STALE_AFTER} = stale pairing key", "r")
                    elif m.group(3) == "112":
                        j.asleep = True
                m = re.search(r"Rejected connection from !bonded device " + MAC, ln)
                if m:
                    self.bonded_rejects += 1
                    self.log(f"{m.group(1)} rejected as !bonded", "r")
                    if not self.args.no_bonded_fix and not bonded_only_disabled():
                        self.log("setting ClassicBondedOnly=false + restarting bluetooth", "y")
                        if fix_bonded_only(False):
                            time.sleep(2)
                            self.bt.start()
                        else:
                            self.log(f"need sudo: rerun, or edit {INPUT_CONF} by hand", "r")

    def _paired_ok(self, j):
        if self.pairing and self.pairing[0] == j.mac:
            self.pairing = None
        j.paired = True
        j.perm_denied = 0
        self.log(f"{j.side} {j.mac} paired - trusting + connecting", "g")
        self.bt.send(f"trust {j.mac}")
        self.bt.send(f"connect {j.mac}")
        j.last_connect = time.time()

    def refresh(self):
        _, out = run(["bluetoothctl", "devices"])
        for m in re.finditer(MAC + r" Joy-Con \((L|R)\)", out):
            mac = m.group(1).upper()
            if mac not in self.jcs:
                self.jcs[mac] = JoyCon(mac, m.group(2))
        for j in self.jcs.values():
            _, info = run(["bluetoothctl", "info", j.mac])
            j.paired = "Paired: yes" in info
            j.trusted = "Trusted: yes" in info
            j.connected = "Connected: yes" in info
        live = set()
        for f in glob.glob("/sys/class/hidraw/*/device/uevent"):
            try:
                txt = open(f).read()
            except OSError:
                continue
            if "Joy-Con" in txt:
                m = re.search(r"HID_UNIQ=(\S+)", txt)
                if m:
                    live.add(norm(m.group(1)))
        for j in self.jcs.values():
            j.hidraw = norm(j.mac) in live
            if j.hidraw or j.connected:
                j.asleep = False

    def winner(self, side):
        return next((j for j in self.jcs.values() if j.side == side and j.ok), None)

    def step(self):
        now = time.time()
        self.handle_events()
        if now - self.last_refresh > 1.5:
            self.last_refresh = now
            self.refresh()
            if not os.path.isdir("/sys/module/hid_nintendo") and sudo(["modprobe", "hid-nintendo"], False):
                self.log("hid-nintendo was unloaded - reloaded", "y")
        for mac, t in self.adv.items():
            if mac in self.jcs:
                j = self.jcs[mac]
                if t > j.adv_last:
                    j.saw_adv(t)
        if self.pairing and now - self.pairing[1] > PAIR_TIMEOUT_S:
            self.log(f"pair {self.pairing[0]} timed out", "y")
            self.bt.send(f"cancel-pairing {self.pairing[0]}")
            self.pairing = None

        for j in self.jcs.values():
            w = self.winner(j.side)
            if w is not None and w is not j:
                j.state = col(f"spare ({j.side} already working)", "d")
                continue
            if j.hidraw:
                j.poll_stream(self.log)
                if j.ok:
                    j.state = col("WORKING - streaming input", "g", "b")
                elif j.h is not None or hid is None:
                    j.state = col("connected, checking input...", "c")
                continue
            if j.h is not None:
                j.close("hidraw gone", self.log)
            if self.pairing and self.pairing[0] == j.mac:
                j.state = col("pairing...", "c")
            elif j.connected:
                j.state = col("BT connected, waiting for HID", "c")
            elif not j.paired:
                if j.advertising and not self.pairing:
                    self.log(f"{j.side} {j.mac} in pairing mode - pairing", "c")
                    self.pairing = (j.mac, now)
                    self.bt.send(f"pair {j.mac}")
                    j.state = col("pairing...", "c")
                else:
                    j.state = col("not paired - HOLD SYNC", "y", "b")
            elif j.perm_denied >= STALE_AFTER or (j.advertising and now - j.adv_first > ADV_STUCK_S):
                why = "stale key" if j.perm_denied >= STALE_AFTER else "in pairing mode but not reconnecting"
                if j.advertising and not self.pairing:
                    self.log(f"{j.side} {j.mac}: {why} - removing + re-pairing", "y")
                    self.bt.send(f"remove {j.mac}")
                    j.paired = False
                    j.perm_denied = 0
                    j.adv_first = now
                    self.adv[j.mac] = now  # it's discoverable, pair as soon as it's re-listed
                    self.pairing = None
                    j.state = col("re-pairing...", "c")
                else:
                    j.state = col(f"{why} - HOLD SYNC", "r", "b")
            else:
                if now - j.last_connect > CONNECT_RETRY_S and (j.connect_proc is None or j.connect_proc.poll() is not None):
                    j.last_connect = now
                    j.connect_proc = subprocess.Popen(
                        ["timeout", "10", "bluetoothctl", "connect", j.mac],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
                    )
                j.state = col("asleep - press any button" if j.asleep else "reconnecting...", "y")

    # ------------------------------------------------------------ UI

    def instruction(self, side):
        name = {"L": "LEFT", "R": "RIGHT"}[side]
        if self.winner(side):
            return col(f"{name}: working", "g", "b")
        mine = [j for j in self.jcs.values() if j.side == side]
        if any(self.pairing and self.pairing[0] == j.mac for j in mine):
            return col(f"{name}: pairing - keep holding SYNC", "c", "b")
        if not mine or any((not j.paired) or j.perm_denied >= STALE_AFTER for j in mine):
            return col(f"{name}: HOLD the SYNC button until the LEDs sweep", "y", "b")
        if any(j.hidraw or j.connected for j in mine):
            return col(f"{name}: connected, checking...", "c", "b")
        return col(f"{name}: press any button  (no luck after ~20s? hold SYNC)", "y", "b")

    def draw(self):
        w = shutil.get_terminal_size((90, 30)).columns
        el, to = int(time.time() - self.t0), self.args.timeout
        out = [
            col(" Joy-Con doctor ", "b") + col(f"  {el // 60}:{el % 60:02d} / {to // 60}:{to % 60:02d}   Ctrl-C to quit", "d"),
            col("─" * min(w, 100), "d"),
            "  ".join(col(("✔ " if ok else "✘ ") + label, "g" if ok else "r") for ok, label, _ in self.checks),
            "",
            "  " + self.instruction("L"),
            "  " + self.instruction("R"),
            col("  SYNC = tiny round button on the flat rail side, between SL and SR. Normal buttons only reconnect.", "d"),
            "",
            col(f"  {'side':4} {'MAC':17}  {'paired':6} {'trust':5} {'BT':3} {'HID':3}  state", "b"),
        ]
        for j in sorted(self.jcs.values(), key=lambda j: (j.side, j.mac)):
            yn = lambda v: col("yes", "g") if v else col("no ", "d")
            adv = col(" ◉", "c") if j.advertising else "  "
            out.append(f"  {j.side:4} {j.mac:17}{adv}{yn(j.paired)}    {yn(j.trusted)}   {yn(j.connected)} {yn(j.hidraw)}  {j.state}")
        if not self.jcs:
            out.append(col("  no Joy-Cons known yet - hold SYNC on each one so they can be discovered", "y"))
        out += ["", col("  ◉ = visible in scan (pairing mode)", "d"), "", col("  log", "b")]
        out += [col(f"  {t} ", "d") + col(m, c) for t, m, c in self.logs]
        sys.stdout.write("\x1b[H" + "\x1b[K\n".join(out) + "\x1b[K\n\x1b[J")
        sys.stdout.flush()

    def loop(self):
        while True:
            self.step()
            self.draw()
            now = time.time()
            if self.winner("L") and self.winner("R"):
                if self.done_at is None:
                    self.done_at = now
                    self.log("both Joy-Cons working - finishing", "g")
                elif now - self.done_at > 1.5:
                    return True
            else:
                self.done_at = None
            if now - self.t0 > self.args.timeout:
                return False
            time.sleep(0.2)

    def shutdown(self):
        for j in self.jcs.values():
            if j.h is not None:
                try:
                    j.h.close()
                except Exception:
                    pass
            if j.connect_proc and j.connect_proc.poll() is None:
                try:
                    os.killpg(j.connect_proc.pid, signal.SIGTERM)
                except OSError:
                    pass
        if self.pairing:
            self.bt.send(f"cancel-pairing {self.pairing[0]}")
        self.bt.stop()
        self.journal.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--timeout", type=int, default=600, help="give up after this many seconds (default 600)")
    ap.add_argument("--no-bonded-fix", action="store_true", help="don't set ClassicBondedOnly=false")
    args = ap.parse_args()

    checks = preflight(args)
    if checks and not checks[0][0] and checks[0][1].startswith("bluetoothctl"):
        sys.exit(1)
    time.sleep(0.8)

    doc = Doctor(args, checks)
    sys.stdout.write("\x1b[?1049h\x1b[?25l\x1b[2J")
    ok = False
    try:
        ok = doc.loop()
    except KeyboardInterrupt:
        pass
    finally:
        doc.shutdown()
        sys.stdout.write("\x1b[?25h\x1b[?1049l")
        sys.stdout.flush()

    print(col("Joy-Con doctor - result", "b"))
    for side in ("L", "R"):
        w = doc.winner(side)
        print(f"  {side}: " + (col(f"working  {w.mac}  (LED {LED[side]})", "g") if w else col("not connected", "r")))
    for t, m, c in doc.logs[-6:]:
        print(col(f"  {t} ", "d") + col(m, c))
    if ok:
        print(col("\nReady. Next: python examples/7_xlerobot_2wheels_teleop_joycon.py", "g"))
    else:
        print(col("\nNot both connected. Rerun and hold SYNC on the missing one; see the log above.", "y"))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
