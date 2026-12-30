"""Offline tests for XLeRobot remote teleop (no robot, no Joy-Cons, no network beyond localhost)."""

import socket
import time

import pytest

from lerobot.robots.xlerobot_2wheels.remote.fake_robot import FakeXLerobot2Wheels
from lerobot.robots.xlerobot_2wheels.remote.protocol import HandIntent, Intent, IntentReceiver, IntentSender
from lerobot.robots.xlerobot_2wheels.remote.supervisor import (
    ENGAGED, FAULT, READY, RECOVERING, Supervisor, SupervisorConfig,
)

POSE = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


class FakeRx:
    """IntentReceiver stand-in with a controllable clock-free age."""

    def __init__(self):
        self.intent = None
        self._age = float("inf")
        self.peer, self.sessions, self.received, self.dropped_stale = None, 0, 0, 0
        self.state_fn = None
        self.seq = 0

    def feed(self, sid="s1", left=True, right=True, rbtn=(), lbtn=(), req=None, age=0.0):
        self.seq += 1
        self.intent = Intent(sid, self.seq, 0.0, HandIntent(left, POSE, 10.0, frozenset(lbtn)),
                             HandIntent(right, POSE, 20.0, frozenset(rbtn)), 0, dict(req or {}))
        self._age = age

    def latest(self):
        return self.intent

    def age(self):
        return self._age


def make(**cfg):
    robot = FakeXLerobot2Wheels()
    rx = FakeRx()
    sup = Supervisor(robot, rx, SupervisorConfig(backoff_s=(0.0,), park_file=cfg.pop("park_file", None) or
                                                 "/nonexistent/park.json", **cfg))
    sup.step(0.02)  # CONNECTING -> READY
    assert sup.state == READY, sup.reason
    return sup, robot, rx


def engage(sup, rx):
    rx.feed()
    sup.command("engage")
    sup.step(0.02)
    assert sup.state == ENGAGED, sup.reason


def test_engage_needs_live_client():
    sup, robot, rx = make()
    sup.command("engage")
    sup.step(0.02)
    assert sup.state == READY  # no intent yet
    rx.feed(left=False, right=False)
    sup.command("engage")
    sup.step(0.02)
    assert sup.state == READY  # no Joy-Con streaming
    engage(sup, rx)


def test_ready_sends_zero_base_and_no_arm_goals():
    sup, robot, rx = make()
    rx.feed(rbtn={"y"})
    sup.step(0.02)
    last = robot.actions[-1]
    assert last == {"x.vel": 0.0, "theta.vel": 0.0}


def test_engaged_drives_base_and_stale_stops_it():
    sup, robot, rx = make()
    engage(sup, rx)
    for _ in range(10):
        rx.feed(rbtn={"y"})
        sup.step(0.02)
    assert robot.actions[-1]["x.vel"] > 0
    assert "left_arm_gripper.pos" in robot.actions[-1]
    rx._age = 0.5  # packets stopped arriving
    sup.step(0.02)
    assert robot.actions[-1]["x.vel"] == 0.0
    assert "left_arm_gripper.pos" not in robot.actions[-1]  # arms hold (no new goals)
    assert sup.state == ENGAGED
    rx._age = 1.5
    sup.step(0.02)
    assert sup.state == READY


def test_base_speed_is_capped():
    sup, robot, rx = make(max_lin=0.15)
    engage(sup, rx)
    for _ in range(200):
        rx.feed(rbtn={"y"})
        sup.step(0.02)
    assert robot.actions[-1]["x.vel"] == pytest.approx(0.15)


def test_new_client_session_disengages_and_baselines_requests():
    sup, robot, rx = make()
    engage(sup, rx)
    rx.feed(sid="s2", req={"engage": 5})
    sup.step(0.02)
    assert sup.state == READY
    sup.step(0.02)
    assert sup.state == READY  # counter 5 was a baseline, not a press
    rx.feed(sid="s2", req={"engage": 6})
    sup.step(0.02)
    assert sup.state == ENGAGED


def test_transient_bus_error_keeps_engaged():
    sup, robot, rx = make()
    engage(sup, rx)
    robot.fail_bus("bus1", 1)  # one dropped packet; probes pass afterwards
    rx.feed()
    sup.step(0.02)
    assert sup.state == ENGAGED


def test_unplugged_bus_recovers_and_needs_reengage():
    sup, robot, rx = make()
    engage(sup, rx)
    robot.unplug("bus2")
    rx.feed()
    sup.step(0.02)
    assert sup.state == RECOVERING and sup.down == {"bus2"}
    for _ in range(3):
        sup.step(0.02)
    assert sup.state == RECOVERING  # still unplugged, retrying, never raising
    robot.replug("bus2")
    sup.step(0.02)
    assert sup.state == READY and robot.reconnects["bus2"] == 1
    rx.feed()
    sup.step(0.02)
    assert sup.state == READY  # never re-engages on its own


def test_missing_calibration_is_fault_not_crash():
    robot = FakeXLerobot2Wheels()

    def no_cal(**kw):
        raise RuntimeError("no calibration file at /x.json")

    robot.connect = no_cal
    sup = Supervisor(robot, FakeRx(), SupervisorConfig(backoff_s=(0.0,)))
    sup.step(0.02)
    assert sup.state == FAULT and "calibration" in sup.reason


def test_connect_retries_until_board_answers():
    robot = FakeXLerobot2Wheels()
    calls = {"n": 0}

    def flaky(**kw):
        calls["n"] += 1
        if calls["n"] < 3:
            raise ConnectionError("Could not connect on port '/dev/ttyACM1'")
        robot.is_connected = True

    robot.connect = flaky
    sup = Supervisor(robot, FakeRx(), SupervisorConfig(backoff_s=(0.0,)))
    for _ in range(3):
        sup.step(0.02)
    assert sup.state == READY


def test_overheated_arm_disengages():
    sup, robot, rx = make()
    engage(sup, rx)
    robot.registers["Present_Temperature"] = 70
    for _ in range(12):  # telemetry rotates through registers
        rx.feed()
        sup.step(0.02)
    assert sup.state == READY and "°C" in sup.reason
    sup.command("engage")
    rx.feed()
    sup.step(0.02)
    assert sup.state == READY


def _temps(sup, robot, rx, readings, motor="left_arm_gripper"):
    """Feed one temperature reading at a time to `motor` through full telemetry rotations."""
    normal = type(robot).read_register
    for t in readings:
        def read(bus, register, t=t):
            values = normal(robot, bus, register)
            if register == "Present_Temperature" and motor in values:
                values[motor] = t
            return values
        robot.read_register = read
        for _ in range(10):  # 2 buses x 5 registers
            rx.feed()
            sup.step(0.02)


def test_garbage_temperature_readings_do_not_disengage():
    sup, robot, rx = make()
    engage(sup, rx)
    # shape of the 2026-12-30 log: 33 °C with isolated jumps
    _temps(sup, robot, rx, [33] * 9 + [150, 33, 33, 93, 73, 33, 67, 33, 33, 126, 33])
    assert sup.state == ENGAGED, sup.reason
    m = sup.telemetry.snapshot()["motors"]["left_arm_gripper"]
    assert (m["temp"], m["temp_raw"], m["temp_glitches"]) == (33, 33, 5)
    assert not any("is hot" in e for _, e in sup.events)


def test_real_overheating_disengages_within_a_second_despite_low_garbage():
    sup, robot, rx = make()
    engage(sup, rx)
    _temps(sup, robot, rx, [60] * 9 + [66] * 4)
    assert sup.state == ENGAGED
    _temps(sup, robot, rx, [66])  # 5th of 9: 5 x 0.2 s
    assert sup.state == READY and "left_arm_gripper" in sup.reason
    _temps(sup, robot, rx, [66, 0, 66, 66, 0])
    sup.command("engage")
    sup.step(0.02)
    assert sup.state == READY and "let it cool" in sup.reason
    _temps(sup, robot, rx, [50] * 9)  # cooled: the message clears, it stays disengaged until asked
    assert sup.state == READY and "OK again" in sup.reason
    engage(sup, rx)


def test_release_arms_and_engage_or_home_holds_them_again():
    sup, robot, rx = make()
    engage(sup, rx)
    sup.command("release")  # works while engaged; the fake robot asserts no arm goal is written while limp
    for _ in range(5):
        rx.feed(rbtn={"y"})
        sup.step(0.02)
    assert sup.state == READY and not robot.arms_torque and "released" in sup.reason
    assert robot.actions[-1] == {"x.vel": 0.0, "theta.vel": 0.0}
    engage(sup, rx)
    assert robot.arms_torque and not sup.released
    sup.command("release")
    sup.step(0.02)
    sup.command("home")
    sup.step(0.02)
    assert robot.arms_torque and robot.actions[-1]["left_arm_wrist_flex.pos"] == 0.0
    sup.command("release")  # drops the held home pose too
    sup.step(0.02)
    sup.command("stop")
    sup.step(0.02)
    assert not robot.arms_torque
    sup.command("hold")
    sup.step(0.02)
    assert robot.arms_torque and sup.state == READY and not any("_arm_" in k for k in robot.actions[-1])


def test_released_arms_stay_released_through_bus_recovery():
    sup, robot, rx = make()
    sup.command("release")
    sup.step(0.02)
    robot.unplug("bus2")
    sup.step(0.02)
    assert sup.state == RECOVERING
    robot.replug("bus2")
    for _ in range(3):
        sup.step(0.02)
    assert sup.state == READY and sup.released and not robot.arms_torque


def test_failed_torque_on_does_not_engage():
    sup, robot, rx = make()
    sup.command("release")
    sup.step(0.02)
    rx.feed()
    robot.unplug("bus1")
    sup._handle("engage", None)
    assert sup.state != ENGAGED and sup.released


def test_home_while_ready_is_logged():
    sup, robot, rx = make()
    sup.command("home")
    sup.step(0.02)
    assert any("home: arms moving" in e for _, e in sup.events)


def test_real_robot_holds_present_pose_before_torque_on(tmp_path):
    from unittest import mock

    from lerobot.robots.xlerobot_2wheels import XLerobot2Wheels, XLerobot2WheelsConfig

    robot = XLerobot2Wheels(XLerobot2WheelsConfig(id="test_release", calibration_dir=tmp_path, cameras={}))
    calls = []
    patches = []
    for name, bus in (("bus1", robot.bus1), ("bus2", robot.bus2)):
        patches += [
            mock.patch.object(bus, "sync_read", side_effect=lambda reg, motors, **k: dict.fromkeys(motors, 1234)),
            mock.patch.object(bus, "sync_write", side_effect=lambda reg, vals, n=name, **k: calls.append((n, reg, vals))),
            mock.patch.object(bus, "write", side_effect=lambda *a, **k: None),
            mock.patch.object(bus, "configure_motors", side_effect=lambda *a, **k: None),
            mock.patch.object(bus, "disable_torque", side_effect=lambda m=None, n=name, **k: calls.append((n, "off", m))),
            mock.patch.object(bus, "enable_torque", side_effect=lambda m=None, n=name, **k: calls.append((n, "on", m))),
        ]
    for p in patches:
        p.start()
    try:
        robot.release_arms()
        assert calls == [("bus1", "off", robot.left_arm_motors), ("bus2", "off", robot.right_arm_motors)]
        for energize in (robot.hold_arms, robot.configure):  # configure() = host restart
            calls.clear()
            energize()
            for bus, arm in (("bus1", robot.left_arm_motors), ("bus2", robot.right_arm_motors)):
                kinds = [c[1] for c in calls if c[0] == bus]
                assert kinds.index("Goal_Position") < kinds.index("on")
                goal = next(c[2] for c in calls if c[:2] == (bus, "Goal_Position"))
                assert set(arm) <= set(goal) and set(goal.values()) == {1234}
                assert not any("wheel" in m for m in goal)
    finally:
        for p in patches:
            p.stop()


def test_short_plus_press_is_counted_as_home():
    """PLUS released during the 2 s recalibration used to swallow the press."""
    from unittest import mock

    from lerobot.robots.xlerobot_2wheels.remote.joycon_source import _fixed_axes_class

    cls = _fixed_axes_class()
    jc = object.__new__(cls)
    buffer = [("plus", 1)]

    def events():
        while buffer:
            yield buffer.pop(0)

    jc.joycon = mock.MagicMock()
    jc.joycon.is_right.return_value = True
    jc.joycon.get_stick_right_vertical.return_value = 1900
    jc.joycon.get_stick_right_horizontal.return_value = 2100
    jc.button = mock.MagicMock(events=events)
    jc.reset_joycon = lambda: buffer.append(("plus", 0))  # let go while it recalibrates
    jc.get_orientation = lambda: (0.0, 0.0, 0.0)
    jc.joycon_stick_v_0, jc.joycon_stick_h_0 = 1900, 2100
    jc.position, jc.offset_position_m = [0, 0, 0], [0, 0, 0]
    jc.change_down_to_gripper, jc.last_gripper_button_state, jc.gripper_state = False, 0, 1
    jc.next_episode_button = jc.restart_episode_button = jc.reset_button = 0
    _, _, control = jc.common_update()
    assert control != 8  # the old signal misses it
    assert jc.home_presses == 1


def test_home_holds_zero_pose(tmp_path):
    sup, robot, rx = make(park_file=tmp_path / "park.json")
    engage(sup, rx)
    sup.command("home")
    sup.step(0.02)
    assert sup.state == READY
    assert robot.actions[-1]["right_arm_elbow_flex.pos"] == 0.0
    sup.command("save_park")
    sup.step(0.02)
    assert (tmp_path / "park.json").is_file()


def test_udp_link_roundtrip_and_stale_drop():
    rx = IntentReceiver(port=0, bind="127.0.0.1", state_fn=lambda: ("READY", "", 50.0))
    try:
        tx = IntentSender("127.0.0.1", rx.port)
        tx.send(HandIntent(True, POSE, 1.0), HandIntent(), 0, {"engage": 1})
        deadline = time.monotonic() + 2
        while rx.latest() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert rx.latest().req == {"engage": 1} and rx.latest().left.ok
        # an old datagram from the same session is ignored
        old = Intent(tx.sid, 0, 0.0).encode()
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(old, ("127.0.0.1", rx.port))
        time.sleep(0.1)
        assert rx.latest().seq == 1 and rx.dropped_stale == 1
        deadline = time.monotonic() + 2
        while tx.rtt_ms is None and time.monotonic() < deadline:
            tx.poll()
            time.sleep(0.01)
        assert tx.rtt_ms is not None and tx.last_ack["st"] == "READY"
    finally:
        rx.close()


def test_arm_mapping_matches_local_script():
    """Same numbers as SimpleTeleopArm.handle_joycon_input in examples/7_..._joycon.py."""
    from lerobot.model.SO101Robot import SO101Kinematics
    from lerobot.robots.xlerobot_2wheels.remote.teleop_logic import ArmMapper

    pose = (0.02, 0.01, 0.03, 0.2, -0.1, 0.0)
    out = ArmMapper("right").update(pose, 33.0)
    j2, j3 = SO101Kinematics().inverse_kinematics(0.1629 + 0.02, 0.1131 + 0.03)
    assert out["right_arm_shoulder_pan.pos"] == pytest.approx(0.01 * 250)
    assert out["right_arm_shoulder_lift.pos"] == pytest.approx(j2)
    assert out["right_arm_elbow_flex.pos"] == pytest.approx(j3)
    assert out["right_arm_wrist_flex.pos"] == pytest.approx(-j2 - j3 + (0.1 * 60 + 10))
    assert out["right_arm_wrist_roll.pos"] == pytest.approx(0.2 * 45)
    assert out["right_arm_gripper.pos"] == 33.0


def test_lost_joycon_disengages():
    sup, robot, rx = make()
    engage(sup, rx)
    rx.feed(right=False)
    sup.step(0.02)
    assert sup.state == READY and "right Joy-Con" in sup.reason
    assert robot.actions[-1]["x.vel"] == 0.0


class LossyProxy:
    """UDP forwarder client<->host adding delay, jitter and loss (an unprivileged `tc netem`)."""

    def __init__(self, target_port, delay=0.08, jitter=0.02, loss=0.05, seed=1):
        import heapq
        import random
        import threading

        self.rng = random.Random(seed)
        self.delay, self.jitter, self.loss = delay, jitter, loss
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.01)
        self.port = self.sock.getsockname()[1]
        self.target = ("127.0.0.1", target_port)
        self.client = None
        self.cut = False
        self.q, self.heapq, self.lock = [], heapq, threading.Lock()
        self.n = 0
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            try:
                raw, addr = self.sock.recvfrom(4096)
                if addr != self.target:
                    self.client = addr
                dest = self.target if addr != self.target else self.client
                if not self.cut and self.rng.random() >= self.loss:
                    when = time.monotonic() + max(0.0, self.rng.gauss(self.delay / 2, self.jitter / 2))
                    self.n += 1
                    self.heapq.heappush(self.q, (when, self.n, raw, dest))
            except TimeoutError:
                pass
            now = time.monotonic()
            while self.q and self.q[0][0] <= now:
                _, _, raw, dest = self.heapq.heappop(self.q)
                self.sock.sendto(raw, dest)


def test_end_to_end_over_lossy_link():
    import threading

    from lerobot.robots.xlerobot_2wheels.remote.joycon_source import FakeHand

    robot = FakeXLerobot2Wheels()
    rx = IntentReceiver(port=0, bind="127.0.0.1")
    sup = Supervisor(robot, rx, SupervisorConfig(backoff_s=(0.0,), park_file="/nonexistent/p.json"))
    threading.Thread(target=sup.run, daemon=True).start()
    proxy = LossyProxy(rx.port, delay=0.08, jitter=0.02, loss=0.05)
    tx = IntentSender("127.0.0.1", proxy.port)
    left, right = FakeHand("left"), FakeHand("right")
    right.buttons = {"y"}
    req = {"engage": 0}
    stop_sending = threading.Event()

    def client():
        while not stop_sending.is_set():
            li, _ = left.read()
            ri, _ = right.read()
            tx.send(li, ri, 0, req)
            time.sleep(1 / 60)

    th = threading.Thread(target=client, daemon=True)
    th.start()
    try:
        time.sleep(0.5)
        req["engage"] += 1  # rides along in every packet: survives the 5% loss
        deadline = time.monotonic() + 3
        while sup.state != ENGAGED and time.monotonic() < deadline:
            time.sleep(0.02)
        assert sup.state == ENGAGED, sup.reason
        time.sleep(1.5)
        assert robot.vel["x.vel"] > 0.05  # driving forward despite delay + loss
        assert 50 < tx.rtt_ms < 200, tx.rtt_ms
        proxy.cut = True  # network gone
        t_cut = time.monotonic()
        while robot.vel["x.vel"] != 0.0 and time.monotonic() - t_cut < 2:
            time.sleep(0.005)
        stopped_after = time.monotonic() - t_cut
        print(f"    rtt {tx.rtt_ms:.0f} ms, base stopped {stopped_after * 1000:.0f} ms after the link was cut")
        assert robot.vel["x.vel"] == 0.0
        assert stopped_after < 0.25 + 0.1 + 0.05, stopped_after  # base_stale + one-way delay + a tick
        time.sleep(1.2)
        assert sup.state == READY  # disengaged after arm_stale_s
    finally:
        stop_sending.set()
        sup.stop()
        proxy.running = False
        rx.close()


def test_real_reconnect_bus_finds_renamed_port_and_holds_pose(tmp_path, monkeypatch=None):
    """XLerobot2Wheels.reconnect_bus with the serial layer mocked: bus2 came back as ttyACM2."""
    import os
    from unittest import mock

    import scservo_sdk as scs

    os.environ["XLEROBOT_DEBUG_DIR"] = str(tmp_path)
    from lerobot.robots.xlerobot_2wheels import XLerobot2Wheels, XLerobot2WheelsConfig

    robot = XLerobot2Wheels(XLerobot2WheelsConfig(id="test_reconnect", calibration_dir=tmp_path, cameras={}))
    answering = {"/dev/ttyACM0": {1, 2, 3, 4, 5, 6, 7, 8}, "/dev/ttyACM2": {1, 2, 3, 4, 5, 6, 9, 10}}

    class PH:
        def __init__(self, port):
            self.port = port

        def openPort(self):
            return self.port in answering

        def setBaudRate(self, b):
            return True

        def closePort(self):
            pass

    class PK:
        def __init__(self, *_):
            pass

        def ping(self, ph, i):
            return (777, scs.COMM_SUCCESS if i in answering.get(ph.port, ()) else -1001, 0)

    calls = []
    bus = robot.bus2
    present = {m: 12.5 for m in bus.motors if not m.startswith("base")}
    with mock.patch.object(scs, "PortHandler", PH), mock.patch.object(scs, "PacketHandler", PK), \
         mock.patch("glob.glob", return_value=["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"]), \
         mock.patch.object(bus, "connect", side_effect=lambda *a, **k: calls.append(("connect", bus.port))), \
         mock.patch.object(bus, "disable_torque", side_effect=lambda *a, **k: calls.append(("torque_off",))), \
         mock.patch.object(bus, "configure_motors", side_effect=lambda *a, **k: None), \
         mock.patch.object(bus, "write", side_effect=lambda *a, **k: None), \
         mock.patch.object(bus, "sync_read", side_effect=lambda reg, motors, **k: {m: present[m] for m in motors}), \
         mock.patch.object(bus, "sync_write", side_effect=lambda reg, vals, **k: calls.append((reg, dict(vals)))), \
         mock.patch.object(bus, "enable_torque", side_effect=lambda motors=None, **k: calls.append(("torque_on", motors))), \
         mock.patch.object(bus.port_handler, "closePort", side_effect=lambda: None):
        robot.reconnect_bus("bus2")

    assert bus.port == "/dev/ttyACM2" and bus.port_handler.port_name == "/dev/ttyACM2"
    assert calls[0] == ("connect", "/dev/ttyACM2")
    goal = [c for c in calls if c[0] == "Goal_Position"]
    assert goal and goal[0][1] == present  # goal = present pose before torque comes on
    order = [c[0] for c in calls]
    assert order.index("Goal_Position") < order.index("torque_on")
    torque = [c for c in calls if c[0] == "torque_on"][0][1]
    assert torque == robot.right_arm_motors and not any("wheel" in m for m in torque)


def test_joycon_calibration_ignores_replies_to_other_commands():
    """A stray 0x21 reply used to be stored as sensor calibration, so a flat Joy-Con read as tilted."""
    from joyconrobotics.joycon import JoyCon

    good = bytes(range(24))

    def reply(sub, body):
        return (bytes([0x21]) + bytes(12) + bytes([0x80, sub]) + body).ljust(49, b"\xee")

    class Dev:
        def __init__(self):
            self.queue, self.writes = [], 0

        def write(self, data):
            self.writes += 1
            if self.writes == 1:  # the first request's answer is lost
                return
            arg = data[-5:]
            other = (0x8026).to_bytes(4, "little") + b"\x02"
            self.queue += [bytes([0x30]).ljust(49, b"\0"), reply(0x40, b""), reply(0x10, other + b"\xff\xff"),
                           reply(0x10, arg + good)]

        def read(self, size, timeout=None):
            return self.queue.pop(0) if self.queue else b""

    jc = object.__new__(JoyCon)
    jc.enable, jc._packet_number, jc._joycon_device = False, 0, Dev()
    jc._close = lambda: None
    assert jc._spi_flash_read(0x6020, 24) == good
    assert jc._joycon_device.writes == 2


def test_home_and_recalibration_level_the_wrist():
    from unittest import mock

    from lerobot.robots.xlerobot_2wheels.remote.joycon_source import _fixed_axes_class
    from lerobot.robots.xlerobot_2wheels.remote.teleop_logic import ArmMapper

    jc = object.__new__(_fixed_axes_class())
    tilt = [0.8, -0.9]
    events = []
    jc.joycon = mock.MagicMock()
    jc.joycon.is_right.return_value = False
    jc.joycon.get_stick_left_vertical.return_value = 2300
    jc.joycon.get_stick_left_horizontal.return_value = 2000
    jc.joycon.get_button_capture.return_value = 0
    jc.button = mock.MagicMock(events=lambda: [events.pop(0) for _ in list(events)])
    jc.reset_joycon = lambda: None
    jc.get_orientation = lambda: (tilt[0], tilt[1], 0.0)
    jc.joycon_stick_v_0, jc.joycon_stick_h_0 = 2300, 2000
    jc.position, jc.offset_position_m = [0.05, 0.02, 0.01], [0.0, 0.0, 0.0]
    jc.change_down_to_gripper, jc.last_gripper_button_state, jc.gripper_state = False, 0, 1
    jc.button_control = 0

    def wrist():
        jc.common_update()
        a = ArmMapper("left").update(jc.levelled([*jc.position, *tilt, 0.0]), 5.0)
        return a["left_arm_wrist_flex.pos"], a["left_arm_wrist_roll.pos"]

    assert abs(wrist()[1]) > 30  # follows gravity until told otherwise
    jc.joycon.get_button_capture.return_value = 1
    flex, roll = wrist()
    assert abs(flex) < 3 and abs(roll) < 0.1 and jc.position == [0.0, 0.0, 0.0]
    jc.joycon.get_button_capture.return_value = 0
    tilt[:] = [0.8, -0.4]  # tilting from there still bends the wrist
    assert wrist()[0] == pytest.approx(flex - 30, abs=0.5)
    events.append(("minus", 1))
    wrist()
    flex, roll = wrist()  # recalibrated: level again
    assert abs(flex) < 3 and abs(roll) < 0.1
