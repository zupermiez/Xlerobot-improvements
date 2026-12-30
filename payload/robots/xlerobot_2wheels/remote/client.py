"""Remote-side entry point: the one command to run on the laptop with the Joy-Cons.

    python examples/remote_client.py                 # robot host 'xlerobot' (Tailscale MagicDNS)
    python examples/remote_client.py my-robot-laptop --no-browser
    python examples/remote_client.py localhost --fake-joycons   # try it against `remote_host.py --fake`

It checks Tailscale, the robot host and the Joy-Cons (running joycon_doctor.py if none is
found), opens the dashboard in the browser and then streams the Joy-Cons to the robot until
Ctrl-C. Joy-Con drops and network drops don't end it: it keeps sending and re-attaches.

Joy-Con controls (same as the local 7_ script, plus):
  hold HOME 1 s   engage / disengage (or the dashboard button, or E)
  PLUS            home pose (arms to zero; engage again afterwards), recalibrates + levels the right wrist
  HOME / CAPTURE  right / left arm to neutral, wrist level at the Joy-Con's current tilt
  MINUS           recalibrates + levels the left wrist
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from pathlib import Path

from . import local_page
from .protocol import CONTROL_PORT, IntentSender

logger = logging.getLogger(__name__)

SEND_HZ = 60
ENGAGE_HOLD_S = 1.0
REPO = Path(__file__).resolve().parents[5]


def _ok(msg):
    print(f"  \033[32m✓\033[0m {msg}")


def _bad(msg):
    print(f"  \033[31m✗\033[0m {msg}")


def _tailscale_path(host: str) -> str:
    """'direct', 'relay', or '' (unknown) from `tailscale ping`."""
    if not shutil.which("tailscale"):
        return ""
    try:
        out = subprocess.run(["tailscale", "ping", "-c", "3", "--until-direct=false", host],
                             capture_output=True, text=True, timeout=8).stdout
    except (subprocess.TimeoutExpired, OSError):
        return ""
    if "via DERP" in out:
        return "relay"
    return "direct" if "via " in out else ""


def preflight(host: str, web_port: int, fake_joycons: bool) -> bool:
    print("Preflight")
    good = True
    if shutil.which("tailscale"):
        try:
            st = json.loads(subprocess.run(["tailscale", "status", "--json"], capture_output=True, text=True,
                                           timeout=5).stdout or "{}")
            if st.get("BackendState") == "Running":
                _ok("Tailscale up")
            else:
                _bad(f"Tailscale is {st.get('BackendState', 'not running')}: run `sudo tailscale up`")
        except (subprocess.TimeoutExpired, OSError, ValueError):
            _bad("couldn't read `tailscale status`")
    try:
        ip = socket.gethostbyname(host)
        _ok(f"robot host {host} -> {ip}")
    except OSError:
        _bad(f"can't resolve {host!r}: is the robot laptop on, and on Tailscale? (tailscale status)")
        return False
    try:
        with urllib.request.urlopen(f"http://{host}:{web_port}/state.json", timeout=4) as r:
            st = json.loads(r.read())
        _ok(f"robot host service answering: {st.get('state')} ({st.get('reason', '')})")
    except Exception as e:
        _bad(f"robot host service not answering on :{web_port} ({e}). On the robot laptop: "
             "`systemctl --user status xlerobot-remote-host` or run examples/remote_host.py")
        good = False
    path = _tailscale_path(host)
    if path == "relay":
        _bad("Tailscale path is RELAYED (DERP): expect +50-150 ms. Often fixes itself after a minute; "
             "UDP-friendly networks give a direct path")
    elif path == "direct":
        _ok("Tailscale path is direct (peer-to-peer)")
    if not fake_joycons:
        good &= check_joycons()
    return good


def _live_joycons() -> set[str]:
    sides = set()
    for ue in Path("/sys/class/hidraw").glob("*/device/uevent"):
        try:
            text = ue.read_text()
        except OSError:
            continue
        if "Joy-Con (L)" in text:
            sides.add("left")
        if "Joy-Con (R)" in text:
            sides.add("right")
    return sides


def check_joycons() -> bool:
    live = _live_joycons()
    if live >= {"left", "right"}:
        _ok("Joy-Cons L + R connected")
        return True
    missing = sorted({"left", "right"} - live)
    _bad(f"Joy-Con missing: {', '.join(missing)}")
    doctor = REPO / "examples" / "joycon_doctor.py"
    if doctor.is_file() and sys.stdin.isatty():
        print("    running joycon_doctor.py (Ctrl-C to skip and continue without them)...")
        try:
            subprocess.run([sys.executable, str(doctor)], check=False)
        except KeyboardInterrupt:
            pass
        live = _live_joycons()
        if live >= {"left", "right"}:
            _ok("Joy-Cons L + R connected")
            return True
    print("    continuing: the client attaches them whenever they show up")
    return False


class StatusLine:
    def __init__(self):
        self.tty = sys.stdout.isatty()
        self.last = 0.0

    def show(self, sender: IntentSender, hands, extra: str = "") -> None:
        now = time.monotonic()
        if now - self.last < 0.25:
            return
        self.last = now
        ack = sender.last_ack or {}
        if sender.link_age() > 1.0:
            st = "\033[31mNO LINK\033[0m"
        else:
            color = {"ENGAGED": "32", "READY": "36", "RECOVERING": "33", "FAULT": "31"}.get(ack.get("st"), "37")
            st = f"\033[{color}m{ack.get('st', '?')}\033[0m"
        rtt = f"{sender.rtt_ms:5.0f} ms" if sender.rtt_ms is not None else "   -- ms"
        dots = " ".join(f"{h.side[0].upper()}{'●' if h.ok else '○'}" for h in hands)
        line = f"{st} | rtt {rtt} | {dots} | robot {ack.get('hz', 0):4.0f} Hz | {ack.get('why', '')} {extra}"
        if self.tty:
            cols = shutil.get_terminal_size((120, 20)).columns
            sys.stdout.write("\r\033[K" + line[: cols + 20])
            sys.stdout.flush()
        else:
            print(line)


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="XLeRobot remote teleop client (Joy-Cons -> robot)")
    p.add_argument("host", nargs="?", default=os.environ.get("XLEROBOT_REMOTE_HOST", "xlerobot"),
                   help="robot laptop's Tailscale name or IP (default $XLEROBOT_REMOTE_HOST or 'xlerobot')")
    p.add_argument("--port", type=int, default=CONTROL_PORT)
    p.add_argument("--web-port", type=int, default=8080)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--skip-preflight", action="store_true")
    p.add_argument("--fake-joycons", action="store_true", help="synthetic input (testing without controllers)")
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.WARNING, format="%(levelname)s %(name)s: %(message)s")
    from lerobot.robots.xlerobot.debug_logs import start_session

    start_session("remote_client")
    if not args.skip_preflight:
        preflight(args.host, args.web_port, args.fake_joycons)
    if not args.no_browser:
        url = local_page.start(args.host, args.web_port)  # this laptop's page, the robot's data
        print(f"Dashboard: {url}  (the robot's own copy: http://{args.host}:{args.web_port})")
        threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()

    if args.fake_joycons:
        from .joycon_source import FakeHand as HandCls
    else:
        from .joycon_source import Hand as HandCls
    left, right = HandCls("left"), HandCls("right")

    sender = None
    while sender is None:
        try:
            sender = IntentSender(args.host, args.port)
        except OSError as e:
            print(f"\rcan't resolve {args.host} ({e}), retrying...", end="")
            time.sleep(2)

    req = {"engage": 0, "disengage": 0, "home": 0}
    home_down_since = None
    plus_seen = 0
    status = StatusLine()
    period = 1.0 / SEND_HZ
    print("\nStreaming. Hold HOME 1 s (right Joy-Con) or press Engage in the dashboard to take control. Ctrl-C quits.")
    try:
        while True:
            t0 = time.monotonic()
            li, _ = left.read()
            ri, plus = right.read()
            # HOME held for ENGAGE_HOLD_S toggles engage, decided by the robot's last reported state
            if "home" in ri.btn:
                if home_down_since is None:
                    home_down_since = t0
                elif home_down_since != -1 and t0 - home_down_since >= ENGAGE_HOLD_S:
                    engaged = (sender.last_ack or {}).get("st") == "ENGAGED"
                    req["disengage" if engaged else "engage"] += 1
                    home_down_since = -1  # once per hold
            else:
                home_down_since = None
            if ri.ok:
                if plus > plus_seen:
                    req["home"] += 1
                plus_seen = plus  # starts over at 0 when the Joy-Con re-attaches
            sender.send(li, ri, 0, req)
            extra = " ".join(f"[{h.side}: {h.attach_error}]" for h in (left, right) if not h.ok and h.attach_error)
            status.show(sender, (left, right), extra)
            rest = period - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
    except KeyboardInterrupt:
        print("\nbye: the robot stops the base at once and disengages within 1 s")


if __name__ == "__main__":
    main()
