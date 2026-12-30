# Remote teleoperation (from anywhere, Joy-Cons on a second laptop)

The robot and its laptop stay at home. On any other Ubuntu laptop with the Joy-Cons paired you run
`xlerobot-remote`: it checks the link, opens the dashboard (cameras, motor temperatures, voltages,
buttons) and streams the Joy-Cons to the robot. Same controls as local Joy-Con teleop.

**Status (2026-12-30):** works on the real robot over the home WiFi, with real cameras. **Not yet run
over Tailscale or the internet.** Details below.

```
REMOTE LAPTOP                                    HOME: ROBOT LAPTOP (systemd service)
 xlerobot-remote                                  examples/remote_host.py
  Joy-Cons -> intent (UDP 60 Hz) ───────────────▶  supervisor, 50 Hz: IK, watchdogs, bus recovery
  ◀── ack (state, RTT) ───────────────────────────  only thread that touches the serial ports
  browser: dashboard  ◀── websocket :8080 ───────   state / telemetry / buttons
           cameras    ◀── WebRTC :8889 ──────────   MediaMTX + ffmpeg (encodes only while watched)
                    all of it inside Tailscale (encrypted, no port forwarding)
```

## Status and next steps

**Verified on the robot (2026-12-30, home WiFi, `xlerobot-remote 192.168.1.105`):**
- Driving with the Joy-Cons, dashboard and cameras (user: "works nice"). First run: delay 6 ms median, 22 ms p95; loop
  49-50 Hz. The host reached 192.168.1.105 by IP; it isn't on Tailscale.
- Median temperature filter: single garbage readings (up to 150 °C) no longer disengage. The left gripper had 28-40
  glitches per session, other motors 0-2. Cause not known.
- Watchdog: a WiFi stall (delay up to 6 s, 19:02) disengaged the robot as designed.
- Joy-Con tilt bug found and fixed: garbage sensor calibration bent the wrists at every Engage. Old code got 34 of 72
  reads wrong, new code 0 of 72, on the real Joy-Cons.

**Only tested offline (39 tests in `payload/tests/remote/`, fake robot, headless browser):** Hold arms after a release, bus recovery after a real 12 V cut.

**Run on the robot, result not recorded (last session, 19:56-20:06):** two short Engages with the tilt fix and wrist
levelling, then Release arms (the host reported torque off and no error). Ask the user how the wrists and arms behaved.

**Open:**
- Wrist cameras left / right not verified. The gripper-nudge check failed both times it was logged (peak change 0.3,
  needs 1.0): look at the dashboard while moving one gripper, then **Swap wrists** if needed.
- Left gripper temperature glitches: check its cable and connector with the 12 V off.
- Right HOME also moves the right arm to neutral when held to *disengage*. Use **E** when holding an object.
- Shoulder lifts warm up while holding the arms (52 °C seen): use **Release arms** in breaks.

**Goal (user, 2026-12-12):** robot and robot laptop stay home. From anywhere, one command (`xlerobot-remote`) on
the remote laptop with the Joy-Cons gives the dashboard (cameras, temperatures) and teleop, e.g. to water plants.
No remote dataset recording. Priorities: one-command reliability (recover, don't crash), lowest latency, a
dashboard that isn't overkill. Someone is usually home, so software safety comes now and the hardware safety
below is documented for later. Cameras: head + 2 wrist USB UVC.

**Resume here:**
1. The robot laptop already runs the current host code (`9ee87a4`; later commits changed only the client side). Start
   the robot, then `xlerobot-remote 192.168.1.105` on the remote laptop.
2. On the robot, with hands clear: tap CAPTURE, hold HOME to engage, check both wrists go level. Then Release arms, Hold arms.
3. Robot laptop: `ONLY=tailscale ./scripts/install_remote_host.sh` (name `xlerobot`, disable key expiry), then
   `ONLY=power` if not done yet.
4. Test from a phone hotspot with plain `xlerobot-remote`: path direct or relayed, delay, all 3 cameras.
5. Fault drills from [First on-robot test](#first-on-robot-test), a long run, then merge `remote-teleop` into main.

**Robot laptop hardware (seen 2026-12-29, enumeration only, nothing streamed yet):** a USB 2.0 7-port hub (two
chained 4-port Huasheng chips) carries both motor boards and both wrist cameras (two identical Sonix "USB2.0_CAM1",
same serial string). The head camera is an Orbbec Gemini 335 in the laptop's USB 3 port at 5 Gbit/s; its color node
(USB interface 4) streams MJPEG 640x480 at 30 fps, the depth (Z16) and IR nodes are skipped. All three cameras list
MJPEG 640x480 at 30 fps. Which wrist camera is left and which is right is not checked yet: the gripper-nudge
check (below) does it at the first Engage.

**Camera discovery, 2026-12-29 (code changed, tested offline + discovery on the real cameras):** cameras are found by
USB serial (Orbbec) or model (wrist pair) in any port, and left/right wrist is decided by nudging each gripper at Engage
(see "Wrist cameras" below). Checked here on the real cameras: discovery picks the Orbbec color node and both wrist
cameras, frames arrive within 0.5–0.8 s, and still-scene motion noise peaks at ~0.6 (the decision threshold is 1.0
above baseline). **Not yet run with the grippers moving**, so the threshold is unproven on real images.

**Choices made in the code** (revisit with the user if they get in the way): the host keeps torque on at exit, so
a service restart doesn't drop the arms. `XLEROBOT_SKIP_MISSING_MOTORS` defaults to 1 in the host (skips head
and wheels only). Arm speed cap is 60. Base caps are 0.3 m/s and 90 °/s. The `7_` teleop script was left as it
is (verified on the robot) instead of importing `teleop_logic.py`.

## Setup

Both laptops first need the normal install (`scripts/install.sh`: conda env, lerobot, payload,
Joy-Con stack) and the **same Tailscale account**.

Robot laptop (at home):
```bash
./scripts/install_remote_host.sh
```
Asks before each step: Tailscale login as `xlerobot` (the name the client looks for), MediaMTX into
`~/.local/bin`, writes `~/.config/xlerobot-remote/host.env` from the cameras it finds (`serial:` / `model:`
sources that work in any USB port, see "Wrist cameras"), lid-close/suspend off, and a systemd user service
`xlerobot-remote-host` that starts at boot and restarts on exit. Run a single step with
`ONLY=tailscale|mediamtx|cameras|power|service`. In the Tailscale admin console, disable key
expiry for the robot laptop, or it drops off the network every few months.

The robot needs a **calibration file** (the service never prompts). Calibrate once locally with
`examples/7_xlerobot_2wheels_teleop_joycon.py` if it's a new machine.

Remote laptop:
```bash
./scripts/install_remote_client.sh     # Tailscale + the `xlerobot-remote` command + app-menu entry
python examples/joycon_doctor.py       # pair one L + one R Joy-Con (once)
```

## Daily use

```bash
xlerobot-remote            # or: xlerobot-remote <robot-tailscale-name-or-ip>
```
1. Preflight: Tailscale up, robot reachable, service answering, path **direct** or relayed, Joy-Cons
   live (runs `joycon_doctor.py` if one is missing).
2. Opens the dashboard: `http://localhost:8088`. The page is this laptop's own `remote/web/index.html` (edit, reload,
   no robot update); data, buttons and video go straight to the robot. The robot's copy at `http://xlerobot:8080`
   still works from any device.
3. Status line: `READY | rtt 34 ms | L● R● | robot 50 Hz | ...`.
4. **Engage**: hold **HOME** on the right Joy-Con for 1 s, or press Engage / `E` in the dashboard.
   Hold HOME again to disengage. **Space** in the dashboard = STOP.

| Joy-Con | Action |
|---|---|
| sticks, R/L, stick-press, tilt | arm end-effector (as local teleop) |
| ZR / ZL | gripper (hold; each press flips open/close) |
| right Y / A / X / B | base forward / back / turn left / turn right |
| left D-pad | head |
| hold right HOME 1 s | engage / disengage |
| right PLUS | home pose (arms to zero), then engage again; also recalibrates that Joy-Con and levels its wrist |
| left MINUS | recalibrates that Joy-Con and levels its wrist |
| tap right HOME / left CAPTURE | that arm to neutral, and the way the Joy-Con is held now becomes "wrist level" |

### Wrist cameras: which is left?

Cameras are found by what they are, not by port (`remote/cameras.py`): `head=serial:CP0F46300026` is the Orbbec
wherever it's plugged in. The two wrist cameras are the same model and report the same serial string, so
`left_wrist=model:05a3:9230 right_wrist=model:05a3:9230` finds both but can't know which is which. So:
- The answer is remembered per USB port (`~/.cache/huggingface/lerobot/xlerobot_remote/wrist_cameras.json`). Same
  ports as last time: nothing happens.
- New ports: at **Engage** the host twitches the left gripper, then the right (15 units towards closed and back; a
  fully closed gripper opens 15 instead), about 3 s plus stream start-up, and watches which camera's picture changes.
  Then it engages. Towards closed means a held object stays held.
- Can't tell (e.g. a gripper holding something, cameras dark): it says so in the events, engages anyway and won't
  twitch again until the cameras move ports. Dashboard: **Identify wrist cams** retries, **Swap wrists** fixes by hand.
- A replugged camera (new `/dev/videoN`) is picked up within 3 s. MediaMTX reads `~/.cache/.../xlerobot_remote/cams/<name>`
  symlinks that the host keeps pointed at the right device.

Dashboard: all cameras at once without scrolling (big view at full height, left / right wrist laid over
its bottom corners; click a small one to trade places with the big one; no stream restarts), state and
reason, client link age, Joy-Con L/R, motor table (position, °C, V, mA, load %, error flags), events,
base speed level (capped by `--max-speed-level`), Release arms / Home / Park / Save as park / Reconnect buses.
**Release arms** switches torque off on both arms so the motors can cool (they drop; head and wheels stay on).
**Hold arms**, Engage or Home switch it back on at the pose the arms are in.
**Park** first needs a pose: put the arms in their rest position by hand (disengaged, at the
robot) or drive them there, then **Save as park**. Park before cutting power so they don't drop.

## What happens when things go wrong

| Event | Robot does |
|---|---|
| no packets for 0.25 s (network hiccup) | base stops, arms hold; resumes when packets return |
| no packets for 1 s / client quit | disengages (needs Engage again) |
| a Joy-Con drops | disengages; the client re-attaches it in the background |
| client restarted (new session) | disengages |
| one dropped bus reply | ignored (bus probed, still answers) |
| bus stops answering / USB re-enumerated (ttyACM1 → ttyACM2) | base stopped, bus reopened and reconfigured with backoff (goal = present pose before torque-on); READY, needs Engage |
| 12 V off / board unplugged at start | keeps retrying the connect |
| head or wheel motor missing | skipped (`XLEROBOT_SKIP_MISSING_MOTORS` defaults to 1 here); arm motors are never skipped |
| arm motor ≥ 55 °C / ≥ 65 °C | warning / disengage, won't engage until cooler. Uses the median of the last 9 readings (~2 s), so a single bad reading is ignored and a real rise acts after ~1 s |
| no calibration file | FAULT on the dashboard (needs a person) |
| wrist cameras in new ports | first Engage twitches each gripper to tell left from right, then engages |
| camera unplugged / replugged | its view goes blank / comes back within ~3 s on the new device |
| host exits or crashes | wheels stopped, arms keep holding (torque stays on); systemd restarts it in 3 s. Reconnecting briefly releases torque while it reconfigures, so the arms sag a little. `XLEROBOT_REMOTE_TORQUE_OFF_ON_EXIT=1` = drop torque on exit like the local scripts |

Arm moves are always slew-limited (`XLEROBOT_ARM_MAX_SPEED`, default 60 here, forced > 0). The base
is capped at 0.3 m/s and 90 °/s (`--max-lin`, `--max-ang`).

## Limits, and how far they can be pushed

| Limit | Reality | What helps |
|---|---|---|
| Network latency | direct Tailscale path in one country ≈ 20–60 ms RTT; via a DERP relay +50–150 ms | preflight shows the path; control runs on the robot, so jitter doesn't shake the arms |
| Video latency | ≈ 120–250 ms glass-to-glass expected | MJPEG camera input, x264 zerolatency, no B-frames, WebRTC. Measure: `--camera test=test` stamps the robot's UTC clock (ms) on the frames; the dashboard header shows yours |
| Home upload | ≈ 1.2 Mbit/s per watched camera | cameras encode only while watched; `--video-kbps` |
| USB bandwidth | 3 raw-YUYV cameras overflow one USB2 controller | MJPEG input (default), spread cameras over ports |
| USB 3 cameras | a USB 3 camera on a USB 2 hub falls back to 480 Mbit/s and shares the hub's one link | plug depth cameras (Orbbec Gemini 335) straight into the laptop's USB 3 port |
| Depth / force | 2D video, no force feedback | wrist cameras; load % in the motor table shows grip effort |
| CPU (i7-8550U) | x264 ≈ 25 % of a core per 640×480 stream; VAAPI ≈ 9 % but this Intel driver only does constant-QP (bitrate floats) | `--encoder vaapi` if the CPU is tight |
| Things software can't fix | laptop hang, brownout, flat battery, seized gearbox | telemetry shows them early; hardware below |
| Calibration | can't be done remotely | service refuses to start without it |

### Hardware safety to add (most valuable first)
Software can't stop the robot if the laptop itself hangs, and **wheel speed is latched in the
servos**: a hung laptop leaves the base rolling.
1. **Heartbeat relay**: an ESP32 + relay on the 12 V line (or only the wheel supply) that cuts power
   unless the laptop toggles a heartbeat (USB serial or GPIO) every ~0.5 s. Covers hangs, crashes,
   unplugged USB.
2. **Remote power switch on its own network path** (e.g. a Shelly relay or smart plug on the 12 V
   supply), switchable from a phone without the robot laptop. Park first: cutting power drops the arms.
3. **Physical e-stop button** on the robot for people at home.
4. Bumper or cliff switches on the base; a wide-angle room camera for situational awareness.

## First on-robot test

With someone at the robot, wheels off the floor, nothing else holding the ports
(`fuser /dev/ttyACM*`; stop the service before local tools: `systemctl --user stop xlerobot-remote-host`):
1. Robot laptop: `python examples/remote_host.py --camera test=test` (plus real `--camera`s).
   Check the debug log and the dashboard on `http://localhost:8080`.
2. Same LAN, remote laptop: `xlerobot-remote <robot-ip>`. Engage, move both arms, head, base, Home,
   save a park pose, Park.
3. Fault drills: kill the client (base stops, then disengages), turn a Joy-Con off, unplug/replug the
   bus2 USB (recovers, needs Engage), pull a head cable.
4. From another network (phone hotspot): RTT, path direct, video latency with the test camera.

## Files
- `payload/robots/xlerobot_2wheels/remote/`: `supervisor.py` (state machine, watchdogs, recovery, wrist camera
  check), `cameras.py` (discovery by serial/model, device symlinks, frame probe, left/right decision),
  `protocol.py` (UDP intent/ack), `teleop_logic.py` (same IK math as the 7_ script), `telemetry.py`,
  `web.py` + `web/index.html`, `video.py`, `host.py`, `client.py`, `local_page.py` (dashboard page
  served on the remote laptop), `joycon_source.py`, `fake_robot.py`
- `payload/robots/xlerobot_2wheels/xlerobot_2wheels.py`: `connect(interactive=False)`, `reconnect_bus()`,
  `probe_bus()` (3-omniwheel `xlerobot.py` doesn't have these yet)
- `payload/examples/remote_host.py`, `remote_client.py`; `payload/tests/remote/` (offline tests, run with
  pytest: `python -m pytest tests/remote`)
- Try it with no hardware: `python examples/remote_host.py --fake --camera test=test` and
  `python examples/remote_client.py localhost --fake-joycons`
