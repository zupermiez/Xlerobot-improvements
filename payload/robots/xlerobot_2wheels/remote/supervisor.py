"""Remote-teleop supervisor: owns the robot, runs the control loop, never dies on a bus error.

States
  CONNECTING  opening the buses (retries with backoff; a missing calibration -> FAULT)
  READY       torque on, arms hold, base held at zero. Joy-Con input is ignored.
  ENGAGED     Joy-Con intent drives arms, head and base.
  RECOVERING  a bus stopped answering: base stopped, that bus reopened and reconfigured with
              backoff. Ends in READY: the operator must engage again.
  FAULT       needs a person (e.g. no calibration file). The "reconnect" command retries.

Watchdogs (ENGAGED): no intent for `base_stale_s` -> base stops, arms hold. No intent for
`arm_stale_s` -> disengage. A new client session, a lost Joy-Con for the right hand (base), or
an over-temperature motor also stop or disengage. Torque is never dropped on purpose: unpowered
arms fall.

Only this loop's thread touches the serial ports. Other threads talk to it through `command()`
and read `snapshot()`.

Wrist cameras: the two wrist cameras are the same model with nothing that tells them apart, so
when they're in USB ports not checked before (cameras.py), Engage first nudges the left gripper,
then the right one (NUDGE units each, towards closed so a held object isn't dropped, back after
OUT_S) while a FrameProbe watches which camera's picture changes. Then it engages. If it can't
tell, it says so, engages anyway and doesn't retry until the cameras move to other ports (the
dashboard's "Identify wrist cams" retries, "Swap wrists" overrides).
"""

from __future__ import annotations

import json
import logging
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

from .cameras import PAIR, FrameProbe, decide
from .protocol import Intent, IntentReceiver
from .telemetry import TEMP_STOP_C, TEMP_WARN_C, Telemetry
from .teleop_logic import ZERO_POSE, ArmMapper, BaseMapper, HeadMapper

logger = logging.getLogger(__name__)

CONNECTING, READY, ENGAGED, RECOVERING, FAULT = "CONNECTING", "READY", "ENGAGED", "RECOVERING", "FAULT"
DEFAULT_PARK_FILE = Path.home() / ".cache/huggingface/lerobot/xlerobot_remote/park_pose.json"

# Wrist camera identification (gripper units: 0 = closed, ~90 = open)
NUDGE = 15.0
IDENT_WAIT_S = 10.0  # for the first frames (MediaMTX starts ffmpeg on demand)
BASE_S, OUT_S, WIN_S, SETTLE_S = 0.8, 0.5, 1.2, 0.3  # baseline; gripper out; whole window per side; end


@dataclass
class SupervisorConfig:
    loop_hz: float = 50.0
    base_stale_s: float = 0.25
    arm_stale_s: float = 1.0
    max_lin: float = 0.3  # m/s cap on the base, whatever the speed level
    max_ang: float = 90.0  # deg/s
    max_speed_level: int = 1  # highest speed level (0-based) the dashboard may select
    transient_limit: int = 3  # bus errors within 1 s, all probes fine, before recovering anyway
    backoff_s: tuple[float, ...] = (0.5, 1.0, 2.0, 5.0)
    park_file: Path = field(default_factory=lambda: DEFAULT_PARK_FILE)


class Supervisor:
    def __init__(self, robot, receiver: IntentReceiver, cfg: SupervisorConfig | None = None, cameras=None,
                 rtsp_port: int | None = None):
        self.robot = robot
        self.rx = receiver
        self.cfg = cfg or SupervisorConfig()
        self.state = CONNECTING
        self.reason = "starting"
        self.speed_level = 0
        self.hz = 0.0
        self.down: set[str] = set()
        self.events: deque[tuple[float, str]] = deque(maxlen=60)
        self.telemetry = Telemetry(robot)
        self.left = ArmMapper("left")
        self.right = ArmMapper("right")
        self.head = HeadMapper()
        self.base = BaseMapper(robot.speed_levels)
        self.hold: dict[str, float] = {}  # arm goals held in READY after Home/Park
        self.released = False  # arms limp (torque off): no arm goals may be written until _hold_arms()
        self.obs: dict[str, float] = {}
        self._cmds: queue.Queue = queue.Queue()
        self._snap: dict = {}
        self._snap_lock = threading.Lock()
        self._running = True
        self._next_try = 0.0
        self._tries = 0
        self._transients: deque[float] = deque()
        self._sid: str | None = None
        self._req_seen: dict[str, int] = {}
        self._warned_temp: set[str] = set()
        self._hot_reason: str | None = None  # READY reason set by an over-temperature disengage
        self._hands: dict[str, bool] = {}
        self.rx.state_fn = lambda: (self.state, self.reason, self.hz)
        self.cams = cameras  # cameras.CameraSet or None
        self.rtsp_port = rtsp_port  # MediaMTX's RTSP port when video runs (FrameProbe reads from it)
        self.clock = time.monotonic
        self.probe_factory = lambda urls: FrameProbe(urls, clock=self.clock)
        self._ident: dict | None = None
        self._ident_failed_ports: frozenset | None = None

    # ------------------------------------------------------------------ API for other threads
    def command(self, name: str, arg=None) -> None:
        self._cmds.put((name, arg))

    def snapshot(self) -> dict:
        with self._snap_lock:
            return dict(self._snap)

    def stop(self) -> None:
        self._running = False

    # ------------------------------------------------------------------ helpers
    def _event(self, msg: str, level=logging.WARNING) -> None:
        logger.log(level, f"[supervisor] {msg}")
        self.events.append((time.time(), msg))

    def _set(self, state: str, reason: str) -> None:
        if state != self.state or reason != self.reason:
            self._event(f"{self.state} -> {state}: {reason}" if state != self.state else reason)
        self.state, self.reason = state, reason

    def _backoff(self) -> None:
        delay = self.cfg.backoff_s[min(self._tries, len(self.cfg.backoff_s) - 1)]
        self._tries += 1
        self._next_try = time.monotonic() + delay

    def _disengage(self, reason: str) -> None:
        self._abort_identify(reason)
        self.base.stop()
        if self.state == ENGAGED:
            self._set(READY, reason)

    def _load_park(self) -> dict[str, float] | None:
        try:
            return json.loads(Path(self.cfg.park_file).read_text())
        except (OSError, ValueError):
            return None

    # ------------------------------------------------------------------ commands
    def _handle(self, name: str, arg) -> None:
        if name == "engage":
            self._try_engage()
        elif name == "disengage":
            self._disengage("disengaged by operator")
        elif name == "stop":
            self._disengage("STOP pressed")
            self.hold = {}
        elif name in ("home", "park"):
            if self.state not in (READY, ENGAGED):
                return
            pose = {f"{p}_arm_{j}.pos": v for p in ("left", "right") for j, v in ZERO_POSE.items()}
            if name == "park":
                park = self._load_park()
                if not park:
                    self._event("no park pose saved yet: put the arms in the rest pose and press 'Save as park'")
                    return
                pose = park
            if not self._hold_arms():
                return
            reason, was = f"{name}: arms moving to the {name} pose, engage to take over again", self.state
            self._disengage(reason)
            if was == READY:  # _disengage() only reports when it was engaged
                self.reason = reason
                self._event(reason)
            self.hold = dict(pose)
            if name == "home":
                self.head.set_pose({"head_motor_1": 0.0, "head_motor_2": 0.0})
        elif name == "release":
            if self.state in (READY, ENGAGED):
                self._release_arms()
        elif name == "hold":
            if self.state == READY and self.released and self._hold_arms():
                self._set(READY, "arms holding where they are, press Engage")
        elif name == "save_park":
            arms = {k: v for k, v in self.obs.items() if "_arm_" in k and k.endswith(".pos")}
            if arms:
                Path(self.cfg.park_file).parent.mkdir(parents=True, exist_ok=True)
                Path(self.cfg.park_file).write_text(json.dumps(arms, indent=1))
                self._event(f"park pose saved to {self.cfg.park_file}")
        elif name == "speed":
            self.speed_level = max(0, min(int(arg), self.cfg.max_speed_level))
            self._event(f"base speed level {self.speed_level + 1}")
        elif name == "identify_cams":
            if self.cams is None or not self.cams.has_pair:
                self._event("no wrist camera pair configured (left_wrist/right_wrist=model:...)")
            elif self.state != READY or self._ident:
                self._event(f"can't check the wrist cameras while {self.state}")
            elif self._hold_arms():
                self._start_identify(then_engage=False)
        elif name == "swap_wrists":
            if self.cams is not None and self.cams.has_pair and not self._ident:
                self.cams.swap_wrists()
                self._event("wrist cameras swapped by the operator (remembered for these ports)")
        elif name == "reconnect":
            if self.state == FAULT:
                self._tries, self._next_try = 0, 0.0
                self._set(CONNECTING, "retrying connect")
            elif self.state in (READY, ENGAGED):
                self._enter_recovery("reconnect requested", all_buses=True)

    def _release_arms(self) -> None:
        """Torque off on both arms so the motors can cool. They drop if nothing supports them."""
        self._disengage("releasing the arms")
        self.hold = {}
        self.released = True  # also when the write below fails halfway: some joints may be limp
        try:
            self.robot.release_arms()
        except Exception as e:
            self._event(f"releasing the arms failed: {str(e).strip()[:120]}")
            if isinstance(e, ConnectionError):
                self._on_bus_error(e)
            return
        self._set(READY, "arms released (torque off); Engage or Home holds them again")

    def _hold_arms(self) -> bool:
        """Torque back on at the present pose if the arms are released. False if that failed."""
        if not self.released:
            return True
        try:
            self.robot.hold_arms()
        except Exception as e:
            self._event(f"can't switch the arms back on: {str(e).strip()[:120]}")
            if isinstance(e, ConnectionError):
                self._on_bus_error(e)
            return False
        self.released = False
        return True

    def _engage_blocker(self) -> str | None:
        if self.state != READY:
            return f"can't engage while {self.state}"
        if self.rx.age() > self.cfg.base_stale_s:
            return "can't engage: no live input from the remote client"
        intent = self.rx.latest()
        if not (intent.left.ok or intent.right.ok):
            return "can't engage: no Joy-Con streaming on the client"
        for prefix in ("left_arm", "right_arm"):
            motor, temp = self.telemetry.hottest(prefix)
            if temp >= TEMP_STOP_C:
                return f"can't engage: {motor} at {temp:.0f} °C (limit {TEMP_STOP_C})"
        return None

    def _try_engage(self) -> None:
        if self._ident:
            return  # already checking the wrist cameras; engages when done
        blocker = self._engage_blocker()
        if blocker:
            self._event(blocker)
            return
        if not self._hold_arms():
            return
        if self.cams is not None and self.cams.needs_identify() and self._wrist_ports() != self._ident_failed_ports:
            self._start_identify(then_engage=True)
            return
        self._engage_now()

    def _engage_now(self) -> None:
        intent = self.rx.latest()
        self.hold = {}
        self.base.stop()
        self._hands = {"left": intent.left.ok, "right": intent.right.ok}
        self._set(ENGAGED, "operator in control")

    # ------------------------------------------------------------------ wrist camera identification
    def _wrist_ports(self) -> frozenset:
        devs = self.cams.status()["devices"] if self.cams is not None else {}
        return frozenset(d["port"] for n, d in devs.items() if n in PAIR and d and "port" in d)

    def _start_identify(self, then_engage: bool) -> None:
        urls = self.cams.probe_urls(self.rtsp_port)
        if not urls:
            self._event("no wrist cameras found to check")
            if then_engage:
                self._engage_now()
            return
        grip = {s: self.obs.get(f"{s}_arm_gripper.pos") for s in ("left", "right")}
        grip = {s: float(p) for s, p in grip.items() if p is not None}
        # Towards closed: a held object stays held (the jaw just stalls). Only a fully closed gripper,
        # which holds nothing, opens a little instead.
        nudge = {s: p - min(NUDGE, p) if p > 5 else p + NUDGE for s, p in grip.items()}
        probe = self.probe_factory(urls)
        probe.start()
        self._ident = {"probe": probe, "t0": self.clock(), "ready_at": None, "grip": grip, "nudge": nudge,
                       "engage": then_engage, "ports": self._wrist_ports()}
        self._set(READY, "checking which wrist camera is which: the grippers twitch")

    def _identify_step(self) -> dict[str, float]:
        ident, now = self._ident, self.clock()
        probe = ident["probe"]
        if ident["ready_at"] is None:
            if probe.ready():
                ident["ready_at"] = now
            elif now - ident["t0"] > IDENT_WAIT_S or len(probe.errors) == len(probe.urls):
                errs = "; ".join(probe.errors.values()) or f"none within {IDENT_WAIT_S:.0f} s"
                self._end_identify(None, f"no frames from the wrist cameras ({errs})")
            return {}
        t = now - ident["ready_at"]
        action = {}
        for i, side in enumerate(("left", "right")):
            if side in ident["nudge"]:
                start = BASE_S + i * WIN_S
                moving = start <= t < start + OUT_S
                action[f"{side}_arm_gripper.pos"] = ident["nudge"][side] if moving else ident["grip"][side]
        if t >= BASE_S + 2 * WIN_S + SETTLE_S:
            r = ident["ready_at"]
            peaks = {cam: {"base": probe.peak(cam, r, r + BASE_S),
                           "left": probe.peak(cam, r + BASE_S, r + BASE_S + WIN_S),
                           "right": probe.peak(cam, r + BASE_S + WIN_S, r + BASE_S + 2 * WIN_S)}
                     for cam in probe.urls}
            sides, detail = decide(peaks)
            self._end_identify(sides, detail)
        return action

    def _end_identify(self, sides: dict[str, str] | None, detail: str) -> None:
        ident, self._ident = self._ident, None
        ident["probe"].stop()
        if sides:
            self.cams.apply_identification(sides)
            self._ident_failed_ports = None
            swapped = any(cam != side for cam, side in sides.items())
            self._event(f"wrist cameras identified{', swapped them' if swapped else ', they were right'} ({detail})")
        else:
            self._ident_failed_ports = ident["ports"]
            self._event(f"couldn't tell the wrist cameras apart: {detail}. Not retrying until they move to other "
                        "ports; 'Identify wrist cams' retries, 'Swap wrists' fixes them by hand")
        if ident["engage"]:
            blocker = self._engage_blocker()
            if blocker:
                self._event(blocker)
            else:
                self._engage_now()
        elif self.state == READY:
            self._set(READY, "connected, press Engage")

    def _abort_identify(self, reason: str) -> None:
        if not self._ident:
            return
        ident, self._ident = self._ident, None
        ident["probe"].stop()
        # Put the grippers back where they were (a later STOP clears this hold again).
        self.hold = {**self.hold, **{f"{s}_arm_gripper.pos": p for s, p in ident["grip"].items()}}
        self._event(f"wrist camera check stopped: {reason}")

    def _check_requests(self, intent: Intent | None) -> None:
        if intent is None:
            return
        if intent.sid != self._sid:
            if self._sid is not None:
                self._disengage("client reconnected (new session), engage again")
            self._sid = intent.sid
            self._req_seen = dict(intent.req)  # a new session's counters are a baseline, not presses
            return
        for name, count in intent.req.items():
            if count != self._req_seen.get(name, 0):
                self._req_seen[name] = count
                self._handle(name, None)

    # ------------------------------------------------------------------ bus faults
    def _enter_recovery(self, why: str, all_buses: bool = False) -> None:
        self._abort_identify(why)
        self.base.stop()
        try:
            self.robot.stop_base()
        except Exception:
            pass  # bus2 itself may be the one that's gone
        names = list(self.robot.active_buses())
        self.down = set(names) if all_buses else {n for n in names if not self.robot.probe_bus(n)}
        if not self.down:
            self.down = set(names)  # repeated errors but probes pass: reopen everything to be sure
        self._tries, self._next_try = 0, 0.0
        self._set(RECOVERING, f"{why}; recovering {', '.join(sorted(self.down))}")

    def _on_bus_error(self, e: Exception) -> None:
        now = time.monotonic()
        self._transients.append(now)
        while self._transients and now - self._transients[0] > 1.0:
            self._transients.popleft()
        names = list(self.robot.active_buses())
        failing = [n for n in names if not self.robot.probe_bus(n)]
        if failing or len(self._transients) > self.cfg.transient_limit:
            self._enter_recovery(f"bus error: {str(e).strip()[:120]}")
        else:
            logger.info(f"[supervisor] transient bus error, buses answer: {e}")

    def _recover_step(self) -> None:
        if time.monotonic() < self._next_try:
            return
        for name in sorted(self.down):
            try:
                self.robot.reconnect_bus(name)
                self.down.discard(name)
                self._event(f"{name} back")
            except Exception as e:
                self.reason = f"{name} not back yet ({str(e).strip()[:100]}), retrying"
        if self.down:
            self._backoff()
        else:
            self._tries = 0
            self.hold = {}
            self._set(READY, "recovered, press Engage to continue")
            if self.released:  # reopening a bus switched its arm back on
                self._release_arms()

    # ------------------------------------------------------------------ main loop
    def _connect_step(self) -> None:
        if time.monotonic() < self._next_try:
            return
        try:
            if not getattr(self.robot, "is_connected", False):
                self.robot.connect(calibrate=False, interactive=False)
            self.obs = self.robot.get_observation()
            self.head = HeadMapper(self.obs)
            self.released = False  # connect() switches torque on
            self._tries = 0
            self._set(READY, "connected, press Engage")
        except Exception as e:
            self._close_ports()
            if "calibration" in str(e).lower():  # needs a person at the robot: retrying won't help
                self._set(FAULT, str(e)[:300])
                return
            # e.g. 12 V off, a board unplugged, a motor missing: retry until it's back
            self._backoff()
            self.reason = f"connect failed ({str(e).strip()[:160]}), retrying"

    def _close_ports(self) -> None:
        """After a failed connect, close whatever got opened so the retry can open it again."""
        for bus in self.robot.active_buses().values():
            try:
                if bus.is_connected:
                    bus.port_handler.closePort()
            except Exception:
                pass

    def _engaged_action(self, dt: float) -> dict[str, float]:
        intent = self.rx.latest()
        age = self.rx.age()
        if age > self.cfg.arm_stale_s:
            self._disengage(f"no input from the client for {age:.1f} s")
            return {"x.vel": 0.0, "theta.vel": 0.0}
        action: dict[str, float] = {}
        fresh = age <= self.cfg.base_stale_s
        if fresh and intent.left.ok:
            action.update(self.left.update(intent.left.pose, intent.left.grip))
            action.update(self.head.update(intent.left.btn, dt))
        if fresh and intent.right.ok:
            action.update(self.right.update(intent.right.pose, intent.right.grip))
            action.update(self.base.update(intent.right.btn, self.speed_level, dt))
        else:
            action.update(self.base.stop())
        # A Joy-Con that comes back has a reset pose: don't let it take over mid-session.
        for side, hand in (("left", intent.left), ("right", intent.right)):
            if self._hands.get(side) and not hand.ok and fresh:
                self._disengage(f"{side} Joy-Con lost on the client, engage again when it's back")
                return {**action, **self.base.stop()}
        return action

    def _check_temps(self) -> None:
        for prefix in ("left_arm", "right_arm", "head", "base"):
            motor, temp = self.telemetry.hottest(prefix)
            if motor is None:
                continue
            if temp >= TEMP_WARN_C and motor not in self._warned_temp:
                self._warned_temp.add(motor)
                self._event(f"{motor} is hot: {temp:.0f} °C")
            elif temp < TEMP_WARN_C - 3:
                self._warned_temp.discard(motor)
            if temp >= TEMP_STOP_C and self.state == ENGAGED and prefix.endswith("arm"):
                self._disengage(f"{motor} at {temp:.0f} °C: let it cool before engaging")
                self._hot_reason = self.reason
        if self._hot_reason is None:
            return
        if self.state != READY or self.reason != self._hot_reason:
            self._hot_reason = None  # something else happened since
        elif all(self.telemetry.hottest(arm)[1] < TEMP_STOP_C for arm in ("left_arm", "right_arm")):
            self._hot_reason = None
            self._set(READY, "arm temperatures OK again, press Engage")

    def _clamp_base(self, action: dict[str, float]) -> None:
        if "x.vel" in action:
            action["x.vel"] = max(-self.cfg.max_lin, min(self.cfg.max_lin, action["x.vel"]))
        if "theta.vel" in action:
            action["theta.vel"] = max(-self.cfg.max_ang, min(self.cfg.max_ang, action["theta.vel"]))

    def step(self, dt: float) -> None:
        """One control cycle. Public so tests can drive the loop without threads or sleeps."""
        while True:
            try:
                name, arg = self._cmds.get_nowait()
            except queue.Empty:
                break
            self._handle(name, arg)
        self._check_requests(self.rx.latest())

        if self.state == CONNECTING:
            self._connect_step()
            return
        if self.state == RECOVERING:
            self._recover_step()
            return
        if self.state == FAULT:
            return

        try:
            self.obs = self.robot.get_observation()
        except ConnectionError as e:
            self._on_bus_error(e)
            return
        self.telemetry.tick()
        self._check_temps()

        if self.state == ENGAGED:
            action = self._engaged_action(dt)
        else:
            action = {**self.hold, **self.head.action()} if self.hold else {}
            if self._ident and self.state == READY:
                action.update(self._identify_step())
            action.update({"x.vel": 0.0, "theta.vel": 0.0})  # keeps re-writing zero to the latched wheels
        self._clamp_base(action)
        try:
            self.robot.send_action(action)
        except ConnectionError as e:
            self._on_bus_error(e)

    def _publish(self) -> None:
        intent = self.rx.latest()
        snap = {
            "state": self.state, "reason": self.reason, "hz": round(self.hz, 1), "speed_level": self.speed_level,
            "max_speed_level": self.cfg.max_speed_level, "down": sorted(self.down),
            "link": {"age": None if intent is None else round(min(self.rx.age(), 999), 2),
                     "peer": self.rx.peer[0] if self.rx.peer else None, "sessions": self.rx.sessions,
                     "received": self.rx.received, "dropped_stale": self.rx.dropped_stale,
                     "left_ok": bool(intent and intent.left.ok), "right_ok": bool(intent and intent.right.ok)},
            "obs": {k: round(v, 1) for k, v in self.obs.items() if isinstance(v, (int, float))},
            "arms_released": self.released,
            "park_saved": Path(self.cfg.park_file).is_file(),
            "cameras": {**self.cams.status(), "identifying": self._ident is not None} if self.cams else None,
            "events": [[round(t, 1), m] for t, m in list(self.events)[-20:]],
            **self.telemetry.snapshot(),
        }
        with self._snap_lock:
            self._snap = snap

    def run(self) -> None:
        period = 1.0 / self.cfg.loop_hz
        last = time.perf_counter()
        last_pub = 0.0
        while self._running:
            t0 = time.perf_counter()
            dt = min(t0 - last, 0.1)
            last = t0
            try:
                self.step(dt)
            except Exception as e:  # a bug or an unexpected error type: stop safely, keep serving
                logger.exception("[supervisor] unexpected error in control step")
                self._enter_recovery(f"unexpected {type(e).__name__}: {e}")
            self.hz = 0.9 * self.hz + 0.1 / max(dt, 1e-3) if dt > 0 else self.hz
            if t0 - last_pub > 0.2:
                self._publish()
                last_pub = t0
            rest = period - (time.perf_counter() - t0)
            if rest > 0:
                time.sleep(rest)
        self._shutdown()

    def _shutdown(self) -> None:
        self._event("shutting down")
        try:
            self.robot.stop_base()
        except Exception:
            pass
        try:
            if getattr(self.robot, "is_connected", False):
                self.robot.disconnect()
        except Exception as e:
            logger.warning(f"[supervisor] disconnect: {e}")
