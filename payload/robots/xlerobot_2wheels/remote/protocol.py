"""Control link between the remote client (Joy-Cons) and the robot host: small JSON datagrams over UDP.

Why UDP: on a lossy WAN, TCP retransmits stall every later packet (head-of-line blocking), so
the arms see a latency spike. Here every packet carries the operator's *whole* intent as absolute
values (Joy-Con pose, gripper, buttons held), so a lost packet doesn't matter: the next one
replaces it. Tailscale (WireGuard) encrypts the link, so nothing here is authenticated beyond
the session id.

One-shot requests (engage, home, ...) ride along as counters (`req`): the client increments a
counter per press and keeps sending the current value in every packet, and the host acts when
a counter changes. A lost packet can't lose a request and a duplicate can't repeat one.

Intent (client -> host), ~60 Hz:
  {"t": "i", "sid": "<client session>", "seq": 17, "ts": <client clock, echoed back>,
   "L": {"ok": 1, "pose": [x, y, z, roll, pitch, yaw], "grip": 45.0, "btn": ["up", ...]},
   "R": {...}, "spd": 0, "req": {"engage": 2, "disengage": 1, "home": 0}}
Ack (host -> client), one per intent:
  {"t": "a", "seq": 17, "ts": <echoed>, "st": "ENGAGED", "why": "...", "hz": 49.8}
"""

from __future__ import annotations

import json
import logging
import socket
import threading
import time
from dataclasses import dataclass, field

logger = logging.getLogger(__name__)

CONTROL_PORT = 7200
MAX_DATAGRAM = 4096
REQUESTS = ("engage", "disengage", "home", "park", "stop")


@dataclass
class HandIntent:
    ok: bool = False  # Joy-Con connected and streaming
    pose: tuple[float, ...] = (0.0,) * 6
    grip: float = 0.0
    btn: frozenset[str] = frozenset()

    @classmethod
    def from_dict(cls, d: dict | None) -> HandIntent:
        if not d:
            return cls()
        pose = tuple(float(v) for v in d.get("pose", ()))
        if len(pose) != 6:
            return cls()
        return cls(ok=bool(d.get("ok")), pose=pose, grip=float(d.get("grip", 0.0)), btn=frozenset(d.get("btn", ())))

    def to_dict(self) -> dict:
        return {"ok": int(self.ok), "pose": [round(v, 5) for v in self.pose], "grip": round(self.grip, 2),
                "btn": sorted(self.btn)}


@dataclass
class Intent:
    sid: str
    seq: int
    ts: float
    left: HandIntent = field(default_factory=HandIntent)
    right: HandIntent = field(default_factory=HandIntent)
    speed: int = 0
    req: dict[str, int] = field(default_factory=dict)
    received_at: float = 0.0  # host monotonic clock

    def encode(self) -> bytes:
        return json.dumps(
            {"t": "i", "sid": self.sid, "seq": self.seq, "ts": self.ts, "L": self.left.to_dict(),
             "R": self.right.to_dict(), "spd": self.speed, "req": self.req},
            separators=(",", ":"),
        ).encode()

    @classmethod
    def decode(cls, raw: bytes) -> Intent | None:
        try:
            d = json.loads(raw)
            if d.get("t") != "i":
                return None
            return cls(
                sid=str(d["sid"]), seq=int(d["seq"]), ts=float(d.get("ts", 0.0)),
                left=HandIntent.from_dict(d.get("L")), right=HandIntent.from_dict(d.get("R")),
                speed=int(d.get("spd", 0)), req={k: int(v) for k, v in d.get("req", {}).items() if k in REQUESTS},
            )
        except (ValueError, KeyError, TypeError):
            return None


def encode_ack(seq: int, ts: float, state: str, why: str = "", hz: float = 0.0) -> bytes:
    return json.dumps({"t": "a", "seq": seq, "ts": ts, "st": state, "why": why, "hz": round(hz, 1)},
                      separators=(",", ":")).encode()


def decode_ack(raw: bytes) -> dict | None:
    try:
        d = json.loads(raw)
        return d if d.get("t") == "a" else None
    except ValueError:
        return None


class IntentReceiver:
    """Host side. A background thread keeps only the newest intent; the control loop polls it.

    A new client session (different `sid`) replaces the old one and resets ordering, so a
    restarted client is accepted at once. Within a session, older or repeated `seq` are dropped.
    `state_fn` supplies what the ack reports (state, reason, loop rate)."""

    def __init__(self, port: int = CONTROL_PORT, bind: str = "0.0.0.0", state_fn=None):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind, port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.state_fn = state_fn or (lambda: ("?", "", 0.0))
        self._lock = threading.Lock()
        self._latest: Intent | None = None
        self.peer: tuple[str, int] | None = None
        self.dropped_stale = 0
        self.received = 0
        self.sessions = 0
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="intent-rx", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            try:
                raw, addr = self.sock.recvfrom(MAX_DATAGRAM)
            except TimeoutError:
                continue
            except OSError:
                if self._running:
                    time.sleep(0.05)
                continue
            intent = Intent.decode(raw)
            if intent is None:
                continue
            intent.received_at = time.monotonic()
            with self._lock:
                cur = self._latest
                if cur is not None and cur.sid == intent.sid and intent.seq <= cur.seq:
                    self.dropped_stale += 1
                    continue
                if cur is None or cur.sid != intent.sid:
                    self.sessions += 1
                    logger.warning(f"[link] client session {intent.sid} from {addr[0]}")
                self._latest = intent
                self.peer = addr
                self.received += 1
            st, why, hz = self.state_fn()
            try:
                self.sock.sendto(encode_ack(intent.seq, intent.ts, st, why, hz), addr)
            except OSError:
                pass

    def latest(self) -> Intent | None:
        with self._lock:
            return self._latest

    def age(self) -> float:
        """Seconds since the newest intent arrived (inf if none yet)."""
        cur = self.latest()
        return float("inf") if cur is None else time.monotonic() - cur.received_at

    def close(self) -> None:
        self._running = False
        self.sock.close()


class IntentSender:
    """Client side: sends intents and tracks round-trip time and loss from the acks."""

    def __init__(self, host: str, port: int = CONTROL_PORT, sid: str | None = None):
        import uuid

        self.addr = (socket.gethostbyname(host), port)
        self.sid = sid or uuid.uuid4().hex[:8]
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.2)
        self.seq = 0
        self.rtt_ms: float | None = None
        self.last_ack: dict | None = None
        self.last_ack_at = 0.0
        self.acked = 0
        # Acks are read on their own thread so the RTT isn't inflated by the send period.
        threading.Thread(target=self._rx_loop, name="ack-rx", daemon=True).start()

    def send(self, left: HandIntent, right: HandIntent, speed: int, req: dict[str, int]) -> None:
        self.seq += 1
        now = time.monotonic()
        intent = Intent(self.sid, self.seq, now, left, right, speed, dict(req))
        try:
            self.sock.sendto(intent.encode(), self.addr)
        except OSError:
            pass  # network down: keep trying, the host's watchdog stops the robot meanwhile

    def poll(self) -> None:
        """Kept for callers that poll; acks are handled by the receive thread."""

    def _rx_loop(self) -> None:
        while True:
            try:
                raw, _ = self.sock.recvfrom(MAX_DATAGRAM)
            except TimeoutError:
                continue
            except OSError:
                time.sleep(0.2)  # e.g. ICMP port unreachable while the host is down
                continue
            ack = decode_ack(raw)
            if ack is None:
                continue
            now = time.monotonic()
            rtt = (now - float(ack.get("ts", now))) * 1000
            self.rtt_ms = rtt if self.rtt_ms is None else 0.8 * self.rtt_ms + 0.2 * rtt
            self.last_ack, self.last_ack_at = ack, now
            self.acked += 1

    def link_age(self) -> float:
        return float("inf") if not self.last_ack_at else time.monotonic() - self.last_ack_at
