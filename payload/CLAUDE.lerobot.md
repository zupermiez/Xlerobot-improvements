# CLAUDE.md

Context for Claude Code sessions opened in this `lerobot` checkout.

## What this checkout is

Upstream [huggingface/lerobot](https://github.com/huggingface/lerobot)
(v0.4.1 on the reference machine), `pip install -e .`'d into the conda
env `lerobot` (python 3.10), with **XLeRobot** files layered on top that
are *not* upstream:

- `src/lerobot/robots/xlerobot/` — 3-omniwheel XLeRobot
- `src/lerobot/robots/xlerobot_2wheels/` — 2-wheel differential-drive variant
  (both carry the same robustness patches: head soft-fail, `skip_missing_motors`,
  `disable_head`/`disable_base`, torque-enable retry — keep them in sync)
- `src/lerobot/robots/xlerobot_mecanum/` — mecanum variant (stock XLeRobot, unused)
- `src/lerobot/model/SO101Robot.py` — analytical IK used by the teleop examples
- `examples/[0-8]_*.py`, `examples/joycon_*.py` — XLeRobot teleop scripts
- `src/lerobot/utils/robot_utils.py` — one-line `precise_sleep = busy_wait` shim
  (XLeRobot code imports `precise_sleep`, which 0.4.1 doesn't have)

These show up as untracked/modified in `git status` — that's expected.

**Source of truth is the sibling repo
[Xlerobot-improvements](https://github.com/zupermiez/Xlerobot-improvements)**
(`../Xlerobot-improvements/payload/`). Its `scripts/install.sh` clones this
checkout, drops the payload in, and installs `joycon-robotics` + the Joy-Con
kernel driver. If you fix something here, copy it back into that repo's
`payload/` and commit/push there — otherwise the next machine loses the fix.

## Getting started on a new machine

```bash
git clone https://github.com/zupermiez/Xlerobot-improvements ~/codeprojects/LEROBOT/Xlerobot-improvements
cd ~/codeprojects/LEROBOT/Xlerobot-improvements
./scripts/install.sh      # system deps, conda env, lerobot, joycon-robotics, payload
./scripts/verify.sh       # checks every layer; run this first when something breaks
```

Then the manual steps it prints: pair Joy-Cons via `bluetoothctl`, power the
motor boards, confirm ports. Details in `../Xlerobot-improvements/docs/`.

Always `conda activate lerobot` before running anything. Agents in a non-interactive shell (where
`conda activate` fails): call the env's python directly, `$(conda info --base)/envs/lerobot/bin/python`
(on the reference machine `~/miniforge3/envs/lerobot/bin/python`).

## Hardware layout (reference robot — 2-wheel base)

Feetech STS3215 servos, two USB buses at 1 Mbps:

| Port | Bus | Motors |
|---|---|---|
| `/dev/ttyACM0` | bus1 (`port1`) | left arm IDs 1–6, head IDs 7–8 |
| `/dev/ttyACM1` | bus2 (`port2`) | right arm IDs 1–6, left wheel ID 9, right wheel ID 10 |

The ttyACM numbers follow plug-in order and swap after a replug/reset. Both
robot classes detect that at connect by pinging the ids only one bus has
(head 7/8 → bus1, wheels 9/10 → bus2; 3-omniwheel: wheel 9 only) on both ports,
and swap `port1`/`port2` for the session with a warning — no config edit needed.
`motor_dashboard.py` assigns boards the same way. A
`Missing motor IDs: 7, 8` on `/dev/ttyACM0` is usually this, not dead head motors.
`lerobot-find-port` identifies which board is which.

Calibration files live in `~/.cache/huggingface/lerobot/calibration/robots/<robot_type>/<id>.json`
and are **not** in git — copy them over or recalibrate on a new machine
(the first run of a teleop script walks through calibration).

## Running teleop

```bash
conda activate lerobot
python examples/7_xlerobot_2wheels_teleop_joycon.py        # 2-wheel, Joy-Con (id my_xlerobot_2wheels_lab)
python examples/7_xlerobot_2wheels_teleop_joycon_smooth.py # same, with smoothed base accel
python examples/4_xlerobot_2wheels_teleop_keyboard.py      # 2-wheel, keyboard
python examples/7_xlerobot_teleop_joycon.py                # 3-omniwheel, Joy-Con (id my_xlerobot)
python examples/joycon_test_read_CN.py                     # Joy-Con connectivity check only
python examples/joycon_doctor.py                           # fix + pair + connect one L and one R Joy-Con (run before teleop)
python examples/motor_dashboard.py                         # read-only live view of every motor register + bus stats; leave it open
python examples/joycon_connect_test.py                     # older: reconnect already-paired Joy-Cons only
python examples/xlerobot_power_monitor.py                  # read-only: per-bus V/mA/flags, logs dropouts to CSV
XLEROBOT_POWER_LOG=1 python examples/4_...py             # same telemetry from inside any teleop run
```

Pick the `xlerobot_2wheels` scripts for a robot with 2 base wheels — the
3-omniwheel `xlerobot` class expects a third wheel motor and fails on connect.

## Which laptop is this?

Two Ubuntu laptops run this same install (`scripts/install.sh`). Find out which one you are on before
running anything:

- **Robot laptop**: sits on the robot at home, wired by USB to both motor boards and the cameras.
  It runs the `xlerobot-remote-host` service (`systemctl --user status xlerobot-remote-host`) and MediaMTX.
  It holds the calibration files and the robot-side `debug_logs/`. All hardware work happens here.
  Check: `ls /dev/serial/by-id/` lists two `1a86` boards.
- **Remote laptop**: travels with the operator and the Joy-Cons, and runs only `xlerobot-remote`
  (`examples/remote_client.py`, set up by `scripts/install_remote_client.sh`). It has no motor boards and needs no
  calibration. Don't run teleop scripts, motor tools or `remote_host.py` here, except with `--fake` for offline tests.
  Its `debug_logs/` covers only the client. The robot's faults and events are on the dashboard
  (`http://xlerobot:8080`) and in the robot laptop's `debug_logs/`. Joy-Con problems here are the same as
  anywhere: run `joycon_doctor.py` and see the Gotchas below. The Intel 8265 2.4 GHz antenna note applies if
  this laptop has that card.

The hardware history below (bus2 dropout, servo swap, calibration) is about the robot and the robot laptop.

## Remote teleop (from anywhere, 2-wheel only)

`../Xlerobot-improvements/docs/remote_teleop.md` has the full guide. In short: the robot laptop runs
`examples/remote_host.py` (systemd user service `xlerobot-remote-host`, installed by
`scripts/install_remote_host.sh`), the remote laptop runs `xlerobot-remote` (= `examples/remote_client.py`).
They talk over Tailscale: UDP 7200 carries Joy-Con intent, :8080 serves the dashboard and websocket,
:8889 serves WebRTC video from MediaMTX. Code: `src/lerobot/robots/xlerobot_2wheels/remote/`. The
supervisor there is the only thread touching the serial ports. It never exits on bus errors: it
recovers the bus, and the operator must Engage again.

- **While the service runs it owns `/dev/ttyACM*`.** Stop it before local teleop, `motor_dashboard.py`
  or bus tools: `systemctl --user stop xlerobot-remote-host`. The web dashboard replaces the motor
  dashboard during remote sessions.
- Try it without hardware: `python examples/remote_host.py --fake --camera test=test` +
  `python examples/remote_client.py localhost --fake-joycons`. Offline tests: `tests/remote/`.
- Status 2026-12-12: tested offline only (fake robot, lossy-link proxy, mocked serial). Not yet run on the
  robot, real cameras or over the internet. The code is on branch `remote-teleop` of Xlerobot-improvements
  (pushed, not merged to main): check out that branch on both laptops until it's merged. Where to resume:
  "Status and next steps" in `docs/remote_teleop.md`.
- Cameras: `--camera head=serial:<usb serial>` / `left_wrist=model:<vid:pid>` work in any USB port. The two
  identical wrist cameras are told apart by a gripper twitch at Engage, remembered per port (`remote/cameras.py`,
  "Wrist cameras" in the doc).
- `examples/7_*` still has its own copy of the teleop classes. `remote/teleop_logic.py` repeats the
  same arm math (a test checks it). Head and base speeds there are per-second instead of per-loop.

## Something broke? Search the index first

`../Xlerobot-improvements/docs/troubleshooting_index.md` lists symptoms and exact error texts with the check, likely cause, fix
and evidence. Search it before debugging: `grep -niE "<part of the error>" ../Xlerobot-improvements/docs/troubleshooting_index.md`.
Checks can be done in any order, and nothing has to be tried offline first. The labels show which ones open a motor port or move
the robot: ask the user before those. After solving a problem, add it to the index. Evidence from other teams' robots
(current as torque, arm lift, power, training) is in `docs/community_findings.md` there.

## Lessons from another team (read before hardware work)

`../Xlerobot-improvements/docs/field_guide_lessons.md` distils the
[XLeRobot Field Guide](https://github.com/ginagina19992023/xlerobot-field-guide), written by a team
that ran an XLeRobot for 2 months (VR teleop, recording, training, policy runs). Read it before
debugging hardware, replacing a servo, recording datasets or training. Their measurements come from
their robot, so treat them as leads until checked here. The points that apply in every session:

- **Never open a serial port on your own while the robot may be in use, even read-only.** Ask
  the user first, and check nothing else holds it (`fuser /dev/ttyACM*`). Their assistant opened a
  bus mid-recording and both arms fell.
- Separate "code changed", "tested offline" and "verified on the robot" in every status note.
- In docs and write-ups, record only what was measured. Keep "Known (measured)" apart from "Not known" and
  label hypotheses as such. When new data contradicts an earlier claim, correct it explicitly. (On 2026-11-27 a
  guessed cause, "power bank over-current", went into known_issues.md as fact; later data disproved it.)
- **High current at low load is friction, not power.** Their right `elbow_flex` gearbox failed the
  same way as our bus2 ID 3. Check by hand first: torque off, turn the joint, compare it with the other
  arm's twin, compare temperatures at rest. **Never raise `Overload_Torque`/`Torque_Limit` to hide a droop.**
- **Power:** their power station's USB-C ports were too weak. Its 12 V car socket (10 A) or a 12 V
  mains supply worked. A brownout drops servo voltage; a seizing gearbox on a good supply doesn't.
- **Replacing a servo:** a new STS3215 is ID 1, so set its ID with it alone on the board. EEPROM writes
  need `Lock = 0`, then a power cycle to prove they stuck. Back up the calibration file, put every joint
  at mid-travel, then answer `c` (not plain ENTER) at the calibration prompt.
  Check a spare's protection registers against its twin (ours came with gripper values 500/250/25 instead of
  1000/310/80), and never torque it on before calibrating (its leftover position limits make it snap).
- Temperatures read on a busy bus can be garbage. Trust readings from a quiet bus.
- Every route that moves the arms needs a motion cap, recording included: keep
  `XLEROBOT_ARM_MAX_SPEED` above 0 (their uncapped reset-to-zero hit a bystander). Stopping drops
  the arms. The only real e-stop is pulling 12 V.
- Wheel speed is latched in the servo: a dead program (or a dead bus2, which carries our wheels)
  leaves the base rolling.

## Gotchas

- **Joy-Con won't connect? Run `python examples/joycon_doctor.py`.** It fixes
  everything seen so far (rfkill, bluetoothd, `hid-nintendo` not loaded,
  BlueZ `ClassicBondedOnly`), then loops: reconnects paired ones, pairs ones in
  pairing mode, and removes + re-pairs on a stale key (`Permission denied (13)`)
  until one L + one R stream input. It tells the user when to hold SYNC (tiny
  button on the rail between SL/SR, hold until the LEDs sweep; normal buttons
  only reconnect). Exits when done, nothing left running.
- **`Rejected connection from !bonded device`** in `journalctl -u bluetooth`:
  Joy-Cons pair without bonding, so BlueZ needs `ClassicBondedOnly=false` in
  `/etc/bluetooth/input.conf` (the doctor sets it; it weakens the
  CVE-2023-45866 fix, acceptable on a robot-dedicated laptop, `--no-bonded-fix`
  to skip).
- **Joy-Cons drop off Bluetooth when idle.** Pairing persists; the connection
  doesn't. Press a button, or rerun the doctor. For first-time pairing + BlueZ auto-reconnect
  config: `sudo bash ../joycon-robotics/joycon-robotics/script/auto_setup_joycon.sh`
  (upstream script — path may be `../joycon-robotics/script/` on a fresh install). Check
  `/sys/class/hidraw/*/device/uevent` (`HID_NAME`) to see which are live.
  Don't hardcode Joy-Con MACs in code — each controller pair differs.
- **Two `hid` packages in the env:** the ctypes `hid` (`hid.Device`) shadows
  hidapi's `hid.device`. `joycon_doctor.py` handles both.
- **Intel 8265 WiFi/BT combo cards (e.g. ThinkPad T480s)** share one antenna
  with 2.4 GHz WiFi: put WiFi on 5 GHz or turn it off if Joy-Cons lag or drop.
- **Joy-Con hidraw permissions** come from `/etc/udev/rules.d/99-nitendo.rules`
  (upstream typo in the name) installed by `joycon-robotics`' `make install`.
- **`hid-nintendo` is a DKMS module** — rebuild after a kernel update
  (`sudo dkms autoinstall`) or Joy-Cons won't show up.
- **Serial permissions:** user must be in the `dialout` group.
- **Head motors 7/8 flaky** → already soft-failed in both robot classes;
  see `docs/known_issues.md` in Xlerobot-improvements before debugging a crash.
- **Partial build / motor not wanted:** env vars `XLEROBOT_SKIP_MISSING_MOTORS=1`,
  `XLEROBOT_DISABLE_HEAD=1`, `XLEROBOT_DISABLE_BASE=1`, `XLEROBOT_ID=<id>` work in
  the 2-wheel 4_/7_ teleop scripts. Arm motors are never auto-skipped, but
  `XLEROBOT_DISABLE_RIGHT_ARM=1` runs left-arm-only teleop: the right arm becomes virtual
  (observations echo its commanded goals, its servos are never touched; with the base also
  disabled bus2 isn't opened at all). Fine for teleop, don't record datasets with it.
- **`Failed to write 'Torque_Enable' ... no status packet`** on connect: a servo
  dropped a reply as its neighbour energized; `configure()` now retries 3×. If it
  still fails on the same ID every time, check the cable into that motor.
- **Wheel motors** are in velocity mode and don't support the Lock register, so
  `configure()` enables torque on the right-arm motors only on bus2 (both
  variants); upstream 2-wheel XLeRobot also configured bus2 twice and never
  bus1 — fixed in this checkout's `xlerobot_2wheels.py`.
- **Teleop crashes a few seconds in with bus2 (right arm + wheels) silent**: RESOLVED 2026-12-12 (faulty right
  elbow servo replaced). History below. If it comes back: originally open,
  cause not found (supply vs ground vs right elbow ID 3). Facts, unknowns and next
  tests are in `docs/known_issues.md` ("bus2 drops out"). Both robot
  classes soft-start (`robots/xlerobot/slew_limit.py`): arm goals ramp, one arm at a
  time. Control it with `XLEROBOT_STARTUP_ORDER=left|right|together`,
  `XLEROBOT_STARTUP_SPEED` and `XLEROBOT_ARM_MAX_SPEED` (units/s, 0 = off).
  **Found 2026-11-28: right elbow servo (bus2 ID 3) is faulty** -- torque-on jams the bus, driving it
  draws ~2 A and collapses the bus2 supply to ~5 V. **Replaced 2026-12-12**; bench tests clean, full Joy-Con
  teleop works (user-confirmed 2026-12-12). Details in known_issues.md
  (the Field Guide team had the same joint fail the same way: see the section above).
  `python examples/bus_experiments.py` runs automated trials (`-t "move=3 limit=200"`, presets
  control/single/all; beeps + speaks when a power cycle is needed).
  `python examples/bus_torque_bisect.py` is the bus debugger (auto-picks the right-arm bus):
  `--info` servo settings, `--watch` torque-off hand/cable-flex test, `--wiggle 1 2 ..` moves joints,
  post-mortem tells power loss from data loss. Every transaction is logged to
  `debug_logs/<time>_bus_torque_bisect/` (events.csv, console.txt, info.json, kernel.log).
- **Every run saves itself** to `debug_logs/<time>_<script>/` in this checkout (teleop via both robot
  classes, bisect, power monitor; `robots/xlerobot/debug_logs.py`): console.txt (all output incl. the
  traceback), meta.json (argv, XLEROBOT_* env, outcome), power.csv with `XLEROBOT_POWER_LOG=1`.
  `debug_logs/index.tsv` lists every run with its outcome; `XLEROBOT_NOTE="..."` labels a run.
  Read these before asking the user to paste output.
- **Servo tools:** `examples/servo_scan.py <port>` (read-only: finds every ID at every baud, dumps all
  registers decoded; use it to check a spare before fitting it). `examples/wheel_test.py <port>` spins wheels
  9/10 slowly both ways (wheels OFF the floor).
- **No pytest in the `lerobot` env** on the robot laptop. Without touching the env:
  `pip install --target <scratch>/pylib pytest`, delete `<scratch>/pylib/packaging*` (newer than lerobot allows), then
  `PYTHONPATH=<scratch>/pylib python -m pytest -p no:cacheprovider tests/remote`.
- **Pushing from an agent shell:** plain `git push` has no credentials there. If `gh` is logged in, use
  `git -c credential.helper='!gh auth git-credential' push`.
- `joyconrobotics` is an editable install from `../joycon-robotics/joycon-robotics`
  with XLeRobot's modified `*.py` overlaid — reinstalling it from PyPI loses that.

## Upstream lerobot conventions

For non-XLeRobot work, upstream rules apply: code in `src/lerobot/`, tests in
`tests/` (`pytest tests/...`), lint with `pre-commit run --all-files` (ruff).
Robots register via `RobotConfig.register_subclass("<name>")` in their config
file and subclass `lerobot.robots.Robot`.
