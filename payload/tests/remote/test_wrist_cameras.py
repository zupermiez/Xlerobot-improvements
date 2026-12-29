"""Offline tests for camera discovery by serial/model and the gripper-nudge wrist camera check."""

import json
import os

from lerobot.robots.xlerobot_2wheels.remote.cameras import CameraSet, FrameProbe, decide, scan
from lerobot.robots.xlerobot_2wheels.remote.fake_robot import FakeXLerobot2Wheels
from lerobot.robots.xlerobot_2wheels.remote.protocol import HandIntent, Intent
from lerobot.robots.xlerobot_2wheels.remote.supervisor import ENGAGED, NUDGE, READY, Supervisor, SupervisorConfig

SONIX = "05a3:9230"
SPECS = {"head": "serial:CP0F46300026", "left_wrist": f"model:{SONIX}", "right_wrist": f"model:{SONIX}"}


# ---------------------------------------------------------------------- fake sysfs
def add_cam(root, port, vidpid, serial, nodes, removable="removable"):
    """nodes: {videoN: interface number}"""
    usb = root / "sys/devices/usb" / port
    usb.mkdir(parents=True, exist_ok=True)
    vid, pid = vidpid.split(":")
    for name, val in (("idVendor", vid), ("idProduct", pid), ("serial", serial), ("product", serial),
                      ("removable", removable)):
        (usb / name).write_text(val + "\n")
    cls = root / "sys/class/video4linux"
    cls.mkdir(parents=True, exist_ok=True)
    for video, iface in nodes.items():
        idir = usb / f"{port}:1.{iface}"
        idir.mkdir(exist_ok=True)
        vdir = cls / video
        vdir.mkdir(exist_ok=True)
        (vdir / "device").unlink(missing_ok=True)
        (vdir / "device").symlink_to(idir)


def robot_laptop(root):
    """The robot laptop as seen 2026-12-29: Orbbec on USB 3, two identical Sonix wrist cameras on the hub."""
    add_cam(root, "1-8", "04f2:b604", "0001", {"video0": 0, "video1": 0}, removable="fixed")
    add_cam(root, "2-1", "2bc5:0800", "CP0F46300026", {"video4": 0, "video5": 0, "video8": 4, "video9": 4})
    add_cam(root, "1-2.1.3", SONIX, "USB2.0_CAM1", {"video10": 0, "video11": 0})
    add_cam(root, "1-2.2", SONIX, "USB2.0_CAM1", {"video12": 0, "video13": 0})
    mjpeg = {"/dev/video0", "/dev/video8", "/dev/video10", "/dev/video12"}  # depth/IR/metadata nodes: no MJPEG
    return lambda: scan(str(root / "sys"), "/dev", lambda dev: {"MJPG"} if dev in mjpeg else {"Z16 "})


def camset(tmp_path, scan_fn=None, killed=None):
    killed = killed if killed is not None else []
    return CameraSet(SPECS, tmp_path / "links", tmp_path / "wrist.json", scan_fn or robot_laptop(tmp_path),
                     kill_fn=killed.append)


def test_scan_finds_one_mjpeg_node_per_usb_camera_and_skips_builtin(tmp_path):
    nodes = robot_laptop(tmp_path)()
    assert {(n.port, n.dev) for n in nodes} == {("2-1", "/dev/video8"), ("1-2.1.3", "/dev/video10"),
                                                 ("1-2.2", "/dev/video12")}


def test_resolve_links_and_unverified_pair(tmp_path):
    killed = []
    cs = camset(tmp_path, killed=killed)
    cs.refresh()
    assert os.readlink(tmp_path / "links/head") == "/dev/video8"
    assert os.readlink(tmp_path / "links/left_wrist") == "/dev/video10"
    assert os.readlink(tmp_path / "links/right_wrist") == "/dev/video12"
    assert cs.sources()["head"] == str(tmp_path / "links/head")
    assert cs.needs_identify()
    assert sorted(killed) == sorted(str(tmp_path / "links" / n) for n in SPECS)
    assert cs.refresh() == []  # nothing changed: no relinks, no flip-flop


def test_identification_is_remembered_by_port(tmp_path):
    cs = camset(tmp_path)
    cs.refresh()
    cs.apply_identification({"left_wrist": "right_wrist", "right_wrist": "left_wrist"})
    assert os.readlink(tmp_path / "links/left_wrist") == "/dev/video12"
    assert json.loads((tmp_path / "wrist.json").read_text()) == {"left_wrist": "1-2.2", "right_wrist": "1-2.1.3"}
    # Next start: same ports -> verified with the remembered sides, no nudge needed
    cs2 = camset(tmp_path)
    cs2.refresh()
    assert not cs2.needs_identify()
    assert os.readlink(tmp_path / "links/left_wrist") == "/dev/video12"


def test_one_known_side_implies_the_other(tmp_path):
    cs = camset(tmp_path)
    cs.refresh()
    cs.apply_identification({"right_wrist": "left_wrist"})  # only one camera reacted clearly
    assert cs.assigned["left_wrist"].port == "1-2.2" and cs.assigned["right_wrist"].port == "1-2.1.3"


def test_moved_camera_needs_identify_again_and_replug_relinks(tmp_path):
    cs = camset(tmp_path)
    cs.refresh()
    cs.apply_identification({"left_wrist": "left_wrist", "right_wrist": "right_wrist"})
    # Replugged in the same port with a new device number: relinked, still verified
    import shutil
    shutil.rmtree(tmp_path / "sys/class/video4linux/video12")
    shutil.rmtree(tmp_path / "sys/class/video4linux/video13")
    add_cam(tmp_path, "1-2.2", SONIX, "USB2.0_CAM1", {"video20": 0})
    scan_fn = lambda: scan(str(tmp_path / "sys"), "/dev", lambda d: {"MJPG"} if d in
                           {"/dev/video8", "/dev/video10", "/dev/video20"} else set())
    cs.scan_fn = scan_fn
    assert cs.refresh() == ["right_wrist"]
    assert os.readlink(tmp_path / "links/right_wrist") == "/dev/video20" and not cs.needs_identify()
    # Moved to another hub port: unknown again
    shutil.rmtree(tmp_path / "sys/class/video4linux/video20")
    add_cam(tmp_path, "1-2.4", SONIX, "USB2.0_CAM1", {"video21": 0})
    cs.scan_fn = lambda: scan(str(tmp_path / "sys"), "/dev", lambda d: {"MJPG"} if d in
                              {"/dev/video8", "/dev/video10", "/dev/video21"} else set())
    cs.refresh()
    assert cs.needs_identify()


def test_decide():
    clear = {"A": {"base": 0.5, "left": 6.0, "right": 0.8}, "B": {"base": 0.4, "left": 0.6, "right": 5.0}}
    assert decide(clear)[0] == {"A": "left_wrist", "B": "right_wrist"}
    assert decide({"A": clear["B"], "B": clear["A"]})[0] == {"A": "right_wrist", "B": "left_wrist"}
    assert decide({"A": {"base": 0.5, "left": 0.7, "right": 0.6}, "B": {"base": 0.5, "left": 0.6, "right": 0.7}})[0] is None
    assert decide({"A": {"base": 0.5, "left": 6, "right": 1}, "B": {"base": 0.5, "left": 6, "right": 1}})[0] is None
    assert decide({"A": {"base": 0.5, "left": 6.0, "right": 0.5}, "B": {"base": 0.5, "left": 0.6, "right": 0.7}})[0] \
        == {"A": "left_wrist"}  # B saw nothing (e.g. that gripper held something): A alone decides
    assert decide({"A": {"base": None, "left": None, "right": None}})[0] is None


# ---------------------------------------------------------------------- supervisor
class FakeRx:
    def __init__(self):
        self.intent, self._age = None, float("inf")
        self.peer, self.sessions, self.received, self.dropped_stale, self.state_fn, self.seq = None, 0, 0, 0, None, 0

    def feed(self):
        self.seq += 1
        pose = (0.0,) * 6
        self.intent = Intent("s1", self.seq, 0.0, HandIntent(True, pose, 10.0, frozenset()),
                             HandIntent(True, pose, 20.0, frozenset()), 0, {})
        self._age = 0.0

    def latest(self):
        return self.intent

    def age(self):
        return self._age


class SimProbe(FrameProbe):
    """No cameras: each 'camera' sees one gripper of the fake robot (or nothing) and reports how much
    it moved since the last sample, plus a little noise."""

    def __init__(self, urls, robot, watches, clock):
        super().__init__(urls, clock=clock)
        self.robot, self.watches, self.last, self.stopped, self.n = robot, watches, {}, False, 0

    def start(self):
        pass

    def stop(self):
        self.stopped = True

    def capture(self):
        self.n += 1
        for cam in self.urls:
            side = self.watches.get(cam)
            pos = self.robot.pos[f"{side}_arm_gripper.pos"] if side else 0.0
            m = abs(pos - self.last.get(cam, pos)) * 2 + 0.3 + 0.1 * (self.n % 3)
            self.last[cam] = pos
            self.samples[cam].append((self.clock(), m))


def run_sup(tmp_path, watches, grip=40.0, steps=400, verified=False):
    cs = camset(tmp_path)
    cs.refresh()
    if verified:
        cs.apply_identification({"left_wrist": "left_wrist", "right_wrist": "right_wrist"})
    robot, rx = FakeXLerobot2Wheels(), FakeRx()
    sup = Supervisor(robot, rx, SupervisorConfig(backoff_s=(0.0,), park_file=tmp_path / "park.json"),
                     cameras=cs, rtsp_port=8554)
    now = [100.0]
    sup.clock = lambda: now[0]
    probes = []
    sup.probe_factory = lambda urls: probes.append(SimProbe(urls, robot, watches, sup.clock)) or probes[-1]
    sup.step(0.02)
    assert sup.state == READY
    robot.pos["left_arm_gripper.pos"] = robot.pos["right_arm_gripper.pos"] = grip
    sup.obs = robot.get_observation()
    rx.feed()
    sup.command("engage")
    for _ in range(steps):
        now[0] += 0.02
        rx.feed()
        sup.step(0.02)
        for p in probes:
            p.capture()
        if sup.state == ENGAGED:
            break
    return sup, robot, cs, probes


def test_engage_nudges_grippers_and_swaps_crossed_wrist_cameras(tmp_path):
    # The camera currently called left_wrist actually looks at the RIGHT gripper
    sup, robot, cs, probes = run_sup(tmp_path, {"left_wrist": "right", "right_wrist": "left"})
    assert sup.state == ENGAGED, sup.reason
    assert len(probes) == 1 and probes[0].stopped
    goals = [a["left_arm_gripper.pos"] for a in robot.actions if "left_arm_gripper.pos" in a]
    assert min(goals) == 40.0 - NUDGE and goals[-1] == 40.0  # towards closed, then back
    assert cs.assigned["left_wrist"].port == "1-2.2" and not cs.needs_identify()
    assert os.readlink(tmp_path / "links/left_wrist") == "/dev/video12"
    assert any("swapped" in m for _, m in sup.events)


def test_closed_gripper_opens_a_little_instead(tmp_path):
    sup, robot, cs, _ = run_sup(tmp_path, {"left_wrist": "left", "right_wrist": "right"}, grip=0.0)
    goals = [a["right_arm_gripper.pos"] for a in robot.actions if "right_arm_gripper.pos" in a]
    assert max(goals) == NUDGE and goals[-1] == 0.0
    assert cs.assigned["left_wrist"].port == "1-2.1.3" and not cs.needs_identify()


def test_inconclusive_engages_anyway_and_does_not_retry(tmp_path):
    sup, robot, cs, probes = run_sup(tmp_path, {})  # no camera sees a gripper
    assert sup.state == ENGAGED and cs.needs_identify()
    assert any("couldn't tell" in m for _, m in sup.events)
    sup.command("disengage")
    sup.step(0.02)
    sup.rx.feed()
    sup.command("engage")
    sup.step(0.02)
    assert sup.state == ENGAGED and len(probes) == 1  # no second nudge for the same ports


def test_verified_cameras_engage_without_nudge(tmp_path):
    sup, robot, cs, probes = run_sup(tmp_path, {}, verified=True, steps=1)
    assert sup.state == ENGAGED and probes == []


def test_stop_during_check_aborts_and_stays_ready(tmp_path):
    sup, robot, cs, probes = run_sup(tmp_path, {"left_wrist": "left", "right_wrist": "right"}, steps=60)
    assert sup.state == READY and sup._ident is not None  # mid-check
    sup.command("stop")
    sup.step(0.02)
    assert sup.state == READY and sup._ident is None and probes[0].stopped and sup.hold == {}
