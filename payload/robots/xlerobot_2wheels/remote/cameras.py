"""Find the cameras by what they are, not by the USB port they're plugged into, and tell the two
identical wrist cameras apart by nudging a gripper.

Camera sources (`--camera name=SOURCE` on remote_host.py):
  serial:CP0F46300026   the camera with this USB serial, in any port (e.g. the Orbbec head camera)
  model:05a3:9230       a camera of this USB vendor:product, in any port. Our two wrist cameras are
                        the same model with the same serial string ("USB2.0_CAM1") and nothing else
                        that differs, so `left_wrist=model:05a3:9230 right_wrist=model:05a3:9230`
                        finds both but can't know which is which: see "wrist pair" below.
  /dev/...              a fixed device path, used as given
  test                  test pattern (video.py)

Only nodes that stream MJPEG count, which skips depth/IR nodes of multi-sensor cameras (the Orbbec
Gemini's color node is the only MJPEG one) and the metadata nodes every UVC camera has. The laptop's
built-in webcam is skipped.

Each camera gets a symlink `<link_dir>/<name>` to its current /dev/videoN, and MediaMTX's ffmpeg
reads the symlink. A background refresh re-scans every few seconds: if a camera was replugged
(new videoN) or the wrists were swapped, the link is updated and the ffmpeg reading it is stopped,
so MediaMTX restarts it on the new device.

Wrist pair: the side each wrist camera belongs to is remembered by USB port in `memory_file`.
If both wrist cameras are in the ports they were in when last checked, nothing needs doing.
Otherwise the pair is "unverified" and the supervisor checks it at the next Engage: it nudges the
left gripper, then the right, and looks at which camera's picture changes (`FrameProbe` + `decide`).
"""

from __future__ import annotations

import fcntl
import json
import logging
import os
import signal
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path

logger = logging.getLogger(__name__)

PAIR = ("left_wrist", "right_wrist")
_STATE_DIR = Path.home() / ".cache/huggingface/lerobot/xlerobot_remote"
DEFAULT_LINK_DIR = _STATE_DIR / "cams"
DEFAULT_MEMORY_FILE = _STATE_DIR / "wrist_cameras.json"

VIDIOC_ENUM_FMT = 0xC0405602  # _IOWR('V', 2, struct v4l2_fmtdesc), 64 bytes
_FMTDESC = "III32sII12s"  # index, type, flags, description, pixelformat, mbus_code, reserved


def list_formats(dev: str) -> set[str]:
    """FourCCs a V4L2 node can capture (e.g. {'MJPG', 'YUYV'}). Empty for metadata nodes or on error.
    Opening a node another process is streaming from is fine: only streaming is exclusive."""
    try:
        fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return set()
    out = set()
    try:
        for i in range(32):
            buf = bytearray(struct.pack(_FMTDESC, i, 1, 0, b"", 0, 0, b""))  # type 1 = video capture
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, buf)
            except OSError:
                break
            out.add(struct.unpack_from("I", buf, 44)[0].to_bytes(4, "little").decode("ascii", "replace"))
    finally:
        os.close(fd)
    return out


@dataclass(frozen=True)
class CamNode:
    dev: str  # /dev/videoN
    port: str  # USB device name in sysfs, e.g. "1-2.2": names the physical port
    vidpid: str  # "05a3:9230"
    serial: str
    product: str


def scan(sys_root: str = "/sys", dev_root: str = "/dev", formats_fn=list_formats) -> list[CamNode]:
    """Every USB camera that streams MJPEG, one node per camera, built-in webcams left out."""
    base = Path(sys_root) / "class/video4linux"
    entries = sorted(base.glob("video*"), key=lambda p: int(p.name[5:]) if p.name[5:].isdigit() else 0)
    out: dict[str, CamNode] = {}
    for v in entries:
        usb = (v / "device").resolve().parent

        def rd(name: str, d: Path = usb) -> str:
            try:
                return (d / name).read_text().strip()
            except OSError:
                return ""

        if not rd("idVendor") or rd("removable") == "fixed" or usb.name in out:
            continue
        dev = f"{dev_root}/{v.name}"
        if "MJPG" not in formats_fn(dev):
            continue
        out[usb.name] = CamNode(dev, usb.name, f"{rd('idVendor')}:{rd('idProduct')}", rd("serial"), rd("product"))
    return list(out.values())


def _kill_readers(path: str) -> int:
    """Stop our own processes (MediaMTX's ffmpeg) that have `path` on their command line."""
    n = 0
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            if path in (proc / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace"):
                os.kill(int(proc.name), signal.SIGTERM)
                n += 1
        except (OSError, ValueError):
            continue
    return n


class CameraSet:
    """Resolves camera sources to devices and keeps the symlinks MediaMTX reads up to date."""

    def __init__(self, specs: dict[str, str], link_dir: Path = DEFAULT_LINK_DIR,
                 memory_file: Path = DEFAULT_MEMORY_FILE, scan_fn=scan, kill_fn=_kill_readers):
        self.specs = dict(specs)
        self.link_dir = Path(link_dir)
        self.memory_file = Path(memory_file)
        self.scan_fn = scan_fn
        self.kill_fn = kill_fn
        self.assigned: dict[str, CamNode | None] = {}
        self.wrists = "n/a"  # n/a | verified | unverified
        self.note = ""
        self._lock = threading.Lock()
        self._running = False
        pair_specs = {self.specs.get(n, "") for n in PAIR}
        self.has_pair = len(pair_specs) == 1 and next(iter(pair_specs)).startswith("model:")

    # ------------------------------------------------------------------ for video.py
    def resolved(self, name: str) -> bool:
        return not self._dynamic(name) or self.assigned.get(name) is not None

    def sources(self) -> dict[str, str]:
        """name -> what ffmpeg should read: the symlink for serial:/model: sources, else the spec."""
        return {n: str(self.link_dir / n) if self._dynamic(n) else s for n, s in self.specs.items()}

    def _dynamic(self, name: str) -> bool:
        return self.specs[name].startswith(("serial:", "model:"))

    # ------------------------------------------------------------------ resolution
    def _load_memory(self) -> dict[str, str]:
        try:
            mem = json.loads(self.memory_file.read_text())
            return {k: v for k, v in mem.items() if k in PAIR and isinstance(v, str)}
        except (OSError, ValueError, AttributeError):
            return {}

    def _resolve(self, nodes: list[CamNode]) -> dict[str, CamNode | None]:
        out: dict[str, CamNode | None] = {}
        claimed: set[str] = set()
        for name, spec in self.specs.items():
            if spec.startswith("serial:"):
                node = next((n for n in nodes if n.serial == spec[7:] and n.port not in claimed), None)
                out[name] = node
                if node:
                    claimed.add(node.port)
        groups: dict[str, list[str]] = {}
        for name, spec in self.specs.items():
            if spec.startswith("model:"):
                groups.setdefault(spec[6:], []).append(name)
        for vidpid, names in groups.items():
            found = sorted((n for n in nodes if n.vidpid == vidpid and n.port not in claimed), key=lambda n: n.port)
            claimed.update(n.port for n in found)
            if self.has_pair and set(names) == set(PAIR):
                out.update(self._resolve_pair(found))
            else:
                for i, name in enumerate(names):
                    out[name] = found[i] if i < len(found) else None
        return out

    def _resolve_pair(self, found: list[CamNode]) -> dict[str, CamNode | None]:
        mem = self._load_memory()
        by_port = {n.port: n for n in found}
        if by_port and set(by_port) <= set(mem.values()):  # every wrist camera is in a port checked before
            self.wrists, self.note = "verified", ""
            return {s: by_port.get(mem.get(s, "")) for s in PAIR}
        # Keep the current guess if the same cameras are still there (don't flip-flop on each refresh).
        cur = {s: self.assigned.get(s) for s in PAIR}
        if {n.port for n in cur.values() if n} == set(by_port) and found:
            pair = {s: by_port[cur[s].port] if cur[s] else None for s in PAIR}
        else:
            pair = {s: found[i] if i < len(found) else None for i, s in enumerate(PAIR)}
        self.wrists = "unverified" if found else "n/a"
        self.note = (f"wrist cameras not checked in these ports yet: Engage nudges the grippers to tell left from right"
                     if found else "no wrist cameras found")
        return pair

    def refresh(self) -> list[str]:
        """Re-scan, update links; returns the names whose device changed."""
        nodes = self.scan_fn()
        with self._lock:
            new = self._resolve(nodes)
            changed = [n for n in new if new[n] != self.assigned.get(n)]
            self.assigned.update(new)
            for name in changed:
                self._relink(name)
        for name in changed:
            node = new[name]
            logger.warning(f"[cameras] {name} -> {node.dev + ' (' + node.product + ', USB ' + node.port + ')' if node else 'not found'}")
        return changed

    def _relink(self, name: str) -> None:
        link = self.link_dir / name
        self.link_dir.mkdir(parents=True, exist_ok=True)
        node = self.assigned.get(name)
        if node is None:
            link.unlink(missing_ok=True)
        else:
            tmp = self.link_dir / f".{name}.tmp"
            tmp.unlink(missing_ok=True)
            tmp.symlink_to(node.dev)
            os.replace(tmp, link)
        self.kill_fn(str(link))  # MediaMTX restarts the stream on the new device when someone watches

    # ------------------------------------------------------------------ wrist pair
    def needs_identify(self) -> bool:
        return self.has_pair and self.wrists == "unverified"

    def apply_identification(self, sides: dict[str, str]) -> None:
        """sides: current wrist name -> the side it really is ("left_wrist"/"right_wrist"). Saves the result."""
        with self._lock:
            cur = {s: self.assigned.get(s) for s in PAIR}
            new = dict(cur)
            for name, side in sides.items():
                new[side] = cur[name]
            if len(sides) == 1:  # one camera decided: the other one is the other side
                (only,) = sides
                other = PAIR[1] if sides[only] == PAIR[0] else PAIR[0]
                rest = PAIR[1] if only == PAIR[0] else PAIR[0]
                new[other] = cur[rest]
            changed = [s for s in PAIR if new[s] != cur[s]]
            self.assigned.update(new)
            for s in changed:
                self._relink(s)
            self._save()
            self.wrists, self.note = "verified", ""
        logger.warning(f"[cameras] wrist cameras identified{' (swapped)' if changed else ''}: "
                       + ", ".join(f"{s}=USB {new[s].port}" for s in PAIR if new[s]))

    def swap_wrists(self) -> None:
        """Operator override: swap the two wrist cameras and remember it."""
        if not self.has_pair:
            return
        self.apply_identification({PAIR[0]: PAIR[1], PAIR[1]: PAIR[0]})

    def forget_wrists(self) -> None:
        with self._lock:
            self.memory_file.unlink(missing_ok=True)
            if self.has_pair:
                self.wrists = "unverified"

    def _save(self) -> None:
        mem = {s: self.assigned[s].port for s in PAIR if self.assigned.get(s)}
        self.memory_file.parent.mkdir(parents=True, exist_ok=True)
        self.memory_file.write_text(json.dumps(mem, indent=1))

    def probe_urls(self, rtsp_port: int | None) -> dict[str, str]:
        """Where FrameProbe reads the wrist cameras: from MediaMTX if it runs (the device may be busy
        streaming), else straight from the device."""
        out = {}
        for s in PAIR:
            if self.assigned.get(s) is not None:
                out[s] = f"rtsp://127.0.0.1:{rtsp_port}/{s}" if rtsp_port else str(self.link_dir / s)
        return out

    def status(self) -> dict:
        with self._lock:
            devices = {}
            for name, spec in self.specs.items():
                node = self.assigned.get(name)
                if not self._dynamic(name):
                    devices[name] = {"dev": spec}
                else:
                    devices[name] = {"dev": node.dev, "port": node.port, "product": node.product} if node else None
            return {"wrists": self.wrists, "note": self.note, "devices": devices}

    # ------------------------------------------------------------------ background refresh
    def start(self, interval: float = 3.0) -> None:
        self._running = True

        def loop():
            while self._running:
                time.sleep(interval)
                try:
                    self.refresh()
                except Exception:
                    logger.exception("[cameras] refresh failed")

        threading.Thread(target=loop, name="cameras", daemon=True).start()

    def stop(self) -> None:
        self._running = False


# ---------------------------------------------------------------------- identification
def motion(prev, frame) -> float:
    """Mean absolute difference of two small grayscale frames (0-255 scale)."""
    import numpy as np

    return float(np.abs(frame.astype(np.int16) - prev.astype(np.int16)).mean())


def open_capture(url: str):
    import cv2

    if url.startswith("rtsp://"):
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")  # MediaMTX here is TCP-only
        return cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    cap = cv2.VideoCapture(url, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    return cap


class FrameProbe:
    """Reads a few cameras in background threads and records (time, motion) per frame, motion being
    the change from the previous frame. Never touches the serial ports."""

    def __init__(self, urls: dict[str, str], opener=open_capture, clock=time.monotonic):
        self.urls = urls
        self.opener = opener
        self.clock = clock
        self.samples: dict[str, list[tuple[float, float]]] = {n: [] for n in urls}
        self.errors: dict[str, str] = {}
        self._running = False

    def start(self) -> None:
        self._running = True
        for name, url in self.urls.items():
            threading.Thread(target=self._grab, args=(name, url), name=f"probe-{name}", daemon=True).start()

    def stop(self) -> None:
        self._running = False

    def ready(self, n: int = 5) -> bool:
        return all(len(s) >= n for s in self.samples.values())

    def _grab(self, name: str, url: str) -> None:
        import cv2

        cap, prev, fails = None, None, 0
        try:
            cap = self.opener(url)
            while self._running:
                ok, frame = cap.read()
                if not ok:
                    fails += 1
                    if fails > 100:
                        self.errors[name] = f"no frames from {url}"
                        return
                    time.sleep(0.05)
                    continue
                if frame.ndim == 3:
                    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                small = cv2.resize(frame, (80, 60), interpolation=cv2.INTER_AREA)
                if prev is not None:
                    self.samples[name].append((self.clock(), motion(prev, small)))
                prev = small
        except Exception as e:  # never take the host down over a camera
            self.errors[name] = f"{type(e).__name__}: {e}"
        finally:
            if cap is not None:
                cap.release()

    def peak(self, name: str, t0: float, t1: float, top: int = 3) -> float | None:
        vals = sorted((m for t, m in self.samples.get(name, []) if t0 <= t < t1), reverse=True)
        return sum(vals[:top]) / len(vals[:top]) if vals else None


def decide(peaks: dict[str, dict[str, float | None]], ratio: float = 2.0, floor: float = 1.0
           ) -> tuple[dict[str, str] | None, str]:
    """peaks: camera -> {"base", "left", "right"} peak motion (baseline, while the left gripper moved,
    while the right one moved). Returns ({camera: side}, explanation) or (None, why not).

    A camera belongs to a side when that side's nudge moved its picture clearly above its own
    baseline (by `floor`) and at least `ratio` times as much as the other side's nudge did."""
    sides: dict[str, str] = {}
    parts = []
    for cam, p in peaks.items():
        if p.get("base") is None or p.get("left") is None or p.get("right") is None:
            parts.append(f"{cam}: too few frames")
            continue
        lft, rgt = p["left"] - p["base"], p["right"] - p["base"]
        parts.append(f"{cam}: left nudge {lft:+.1f}, right nudge {rgt:+.1f}")
        if lft > floor and lft >= ratio * max(rgt, 0.0):
            sides[cam] = PAIR[0]
        elif rgt > floor and rgt >= ratio * max(lft, 0.0):
            sides[cam] = PAIR[1]
    detail = "; ".join(parts)
    if not sides:
        return None, f"no camera reacted clearly to a gripper nudge ({detail})"
    if len(set(sides.values())) < len(sides):
        return None, f"both cameras reacted to the same gripper ({detail})"
    return sides, detail
