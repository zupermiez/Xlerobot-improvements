"""Robot-side entry point: supervisor + UDP control link + dashboard + video.

    python examples/remote_host.py --camera head=serial:CP0F46300026 \
        --camera left_wrist=model:05a3:9230 --camera right_wrist=model:05a3:9230
    python examples/remote_host.py --fake --camera test=test     # no robot: try it out

Robot env vars as for the local teleop scripts: XLEROBOT_ID, XLEROBOT_SKIP_MISSING_MOTORS,
XLEROBOT_DISABLE_HEAD / _BASE / _RIGHT_ARM, XLEROBOT_ARM_MAX_SPEED (forced > 0 here).
Runs until Ctrl-C / SIGTERM (systemd). Every run is logged to debug_logs/<time>_remote_host/.
"""

from __future__ import annotations

import argparse
import logging
import os
import signal
import socket
import threading

from .cameras import CameraSet
from .protocol import CONTROL_PORT, IntentReceiver
from .supervisor import Supervisor, SupervisorConfig
from .video import RTSP_PORT, VideoServer
from .web import DashboardServer

logger = logging.getLogger(__name__)


def make_robot(fake: bool):
    if fake:
        from .fake_robot import FakeXLerobot2Wheels

        return FakeXLerobot2Wheels()
    from lerobot.robots.xlerobot_2wheels import XLerobot2Wheels, XLerobot2WheelsConfig

    env = os.environ.get
    cfg = XLerobot2WheelsConfig(
        id=env("XLEROBOT_ID", "my_xlerobot_2wheels_lab"),
        # On by default here (off in the local scripts): a dead head/wheel motor must not keep the
        # robot offline or block bus recovery while nobody is home. Arm motors are never skipped.
        skip_missing_motors=env("XLEROBOT_SKIP_MISSING_MOTORS", "1") == "1",
        disable_head=env("XLEROBOT_DISABLE_HEAD") == "1",
        disable_base=env("XLEROBOT_DISABLE_BASE") == "1",
        disable_right_arm=env("XLEROBOT_DISABLE_RIGHT_ARM") == "1",
        cameras={},  # cameras belong to the video pipeline, never to the control loop
        # Unattended: a service stop/restart must not drop the arms. Wheels are still stopped on
        # exit. XLEROBOT_REMOTE_TORQUE_OFF_ON_EXIT=1 restores the local scripts' behaviour.
        disable_torque_on_disconnect=env("XLEROBOT_REMOTE_TORQUE_OFF_ON_EXIT") == "1",
    )
    return XLerobot2Wheels(cfg)


def parse_cameras(specs: list[str]) -> dict[str, str]:
    cams = {}
    for spec in specs:
        name, _, src = spec.partition("=")
        if not name or not src:
            raise SystemExit(f"--camera wants name=serial:...|model:vid:pid|/dev/...|test, got {spec!r}")
        cams[name] = src
    return cams


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="XLeRobot 2-wheel remote teleop host")
    p.add_argument("--fake", action="store_true", help="simulated robot (no serial ports)")
    p.add_argument("--port", type=int, default=CONTROL_PORT, help="UDP control port")
    p.add_argument("--web-port", type=int, default=8080)
    p.add_argument("--camera", action="append", default=[], metavar="NAME=SOURCE",
                   help="repeatable, first is the main view. SOURCE: serial:<usb serial> | model:<vid:pid> "
                        "(any USB port; left_wrist+right_wrist of one model are told apart by a gripper nudge) "
                        "| /dev/... | test (test pattern with clock)")
    p.add_argument("--encoder", choices=["x264", "vaapi"], default="x264")
    p.add_argument("--video-kbps", type=int, default=1200)
    p.add_argument("--video-size", default="640x480")
    p.add_argument("--video-fps", type=int, default=30)
    p.add_argument("--input-format", default="mjpeg", help="camera pixel format ('' = camera default)")
    p.add_argument("--max-speed-level", type=int, default=2, help="highest base speed level selectable (1-3)")
    p.add_argument("--max-lin", type=float, default=0.3, help="base speed cap, m/s")
    p.add_argument("--max-ang", type=float, default=90.0, help="base turn cap, deg/s")
    p.add_argument("--loop-hz", type=float, default=50.0)
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    from lerobot.robots.xlerobot.debug_logs import start_session

    session = start_session("remote_host")

    # Every route that moves the arms needs a motion cap (field guide): never run uncapped here.
    raw = os.environ.get("XLEROBOT_ARM_MAX_SPEED", "")
    try:
        capped = raw == "" or float(raw) > 0
    except ValueError:
        capped = False
    if not capped:
        logger.warning(f"XLEROBOT_ARM_MAX_SPEED={raw!r} would remove the arm speed cap; using 60 for remote teleop")
        os.environ["XLEROBOT_ARM_MAX_SPEED"] = "60"
    elif raw == "":
        os.environ["XLEROBOT_ARM_MAX_SPEED"] = "60"

    robot = make_robot(args.fake)
    rx = IntentReceiver(port=args.port)
    cams = parse_cameras(args.camera)
    camset = CameraSet(cams) if any(v.startswith(("serial:", "model:")) for v in cams.values()) else None
    if camset is not None:
        camset.refresh()
        camset.start()
    video = VideoServer(camset.sources() if camset else cams, session.dir, encoder=args.encoder,
                        size=args.video_size, fps=args.video_fps, kbps=args.video_kbps, input_format=args.input_format)
    video.start()
    sup = Supervisor(robot, rx, SupervisorConfig(
        loop_hz=args.loop_hz, max_lin=args.max_lin, max_ang=args.max_ang,
        max_speed_level=max(0, min(args.max_speed_level, 3) - 1)),
        cameras=camset, rtsp_port=RTSP_PORT if video.available else None)
    if not cams:
        note = "No cameras configured: start the host with --camera head=/dev/v4l/by-path/... (or --camera test=test)."
    elif not video.available:
        note = "Video off: mediamtx isn't installed on the robot laptop (scripts/install_remote_host.sh, step mediamtx)."
    else:
        note = ""
    web = DashboardServer(sup, port=args.web_port, cameras=list(cams) if video.available else [], video_note=note)
    web.start()

    def on_signal(signum, _frame):
        logger.warning(f"signal {signum}: stopping")
        sup.stop()

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    logger.warning(f"remote host up: dashboard http://{socket.gethostname()}:{args.web_port}  "
                   f"control udp/{rx.port}{'  [FAKE ROBOT]' if args.fake else ''}")
    worker = threading.Thread(target=sup.run, name="control")
    worker.start()
    try:
        while worker.is_alive():
            worker.join(0.5)
    finally:
        sup.stop()
        worker.join(5)
        video.stop()
        if camset is not None:
            camset.stop()
        rx.close()


if __name__ == "__main__":
    main()
