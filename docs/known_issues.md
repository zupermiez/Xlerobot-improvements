# Known issues and fixes

## Head motors (ids 7/8) crash teleop on a flaky bus

**Symptom:**
```
ConnectionError: Failed to sync read 'Present_Position' on ids=[7, 8] after 1 tries.
[TxRxResult] Incorrect status packet!
```
raised from `xlerobot.py`'s `get_observation()` (or `send_action()`),
killing the whole teleop script over the head pan/tilt motors — the
least critical joints (last in the daisy-chain on `bus1`, sharing the
bus with the left arm).

**Fix applied** in `payload/robots/xlerobot/xlerobot.py` and
`payload/robots/xlerobot_2wheels/xlerobot_2wheels.py`: reads/writes
to the head motors go through `_read_head_pos_soft()` / a try/except
around the head `sync_write`, which catch `ConnectionError`, log a
warning, and fall back to the last known-good head position (or hold
still) instead of crashing. Left/right arms and base are untouched —
those still hard-fail on a dropped connection, which is what you want
for anything safety/motion-critical.

This masks symptoms of a genuinely flaky connection on that bus segment
(daisy-chain wiring, baud rate, termination) — worth checking the
physical connection to motors 7/8 if the warning fires a lot, since the
patch avoids the crash but doesn't fix marginal hardware.

If it needs tightening further (e.g. retry a couple of times before
falling back rather than giving up after one try), bump `num_retry` on
the head-motor `sync_read`/`sync_write` calls specifically.

## Missing/renumbered base wheels (or head) crash `connect()` outright

**Symptom:**
```
FeetechMotorsBus motor check failed on port '/dev/ttyACM1':

Missing motor IDs:
  - 7 (expected model: 777)
  - 8 (expected model: 777)
```
This is a *different* failure from the runtime one above — it happens
during `robot.connect()`'s initial handshake, before teleop even
starts, and aborts the whole connection (both buses), not just the
head. Easy to misdiagnose: ids `7`/`8` exist on **both** buses with
different meanings — `bus1`/port1 (left arm) uses them for
`head_motor_1`/`head_motor_2`, `bus2`/port2 (right arm) uses them for
`base_left_wheel`/`base_back_wheel` (`base_right_wheel` is `9`). Check
*which port* the error names before assuming it's the head.

Root cause on a second arm pair: the base wheel motors were physically
configured with different IDs than the software expects (e.g. found
`9,10` instead of the expected `7,8,9`) — not simply absent hardware.
Confirm with a live scan (no need to unplug anything):
```python
from lerobot.motors.feetech import FeetechMotorsBus
for port in ["/dev/ttyACM0", "/dev/ttyACM1"]:
    print(port, FeetechMotorsBus.scan_port(port))
```

(On the 2-wheel variant the wheels are ids `9`/`10` on `bus2`, so ids `7`/`8`
there mean the head on `bus1`.)

**Fix applied:** `skip_missing_motors` (default `False`) on both
`XLerobotConfig` and `XLerobot2WheelsConfig`.
When `True`, a motor-check failure during `connect()` drops just the
unresponsive head/base motor IDs (logged loudly per motor) instead of aborting —
the rest of the robot still connects. `get_observation`/`send_action`/
`stop_base` degrade gracefully: a fully/partially missing head returns
no head observation and skips head writes; a base with fewer than all
its wheels (3 omni / 2 differential) reports zero velocity and skips base
writes entirely (partial wheel kinematics isn't meaningful). Left/right
arms are never droppable this way — a missing arm motor still hard-fails,
since that's safety/motion-critical. (Before Nov 2026 the code didn't
actually enforce this and would drop a missing arm motor too, crashing
teleop later with a `KeyError`; it now re-raises the original error.)

`disable_head` / `disable_base` (same configs) skip the head/base up front
even if they respond — no handshake expectation, no calibration prompt.

Enable via env vars in the shipped `4_`/`7_` example scripts of both
variants without editing code (`XLEROBOT_ID=<id>` overrides the robot id too):
```bash
XLEROBOT_SKIP_MISSING_MOTORS=1 python payload/examples/7_xlerobot_teleop_joycon.py
XLEROBOT_DISABLE_HEAD=1 python payload/examples/7_xlerobot_2wheels_teleop_joycon.py
```
or directly: `XLerobotConfig(id="my_xlerobot", skip_missing_motors=True)`.

This masks a real mismatch rather than fixing it — if you actually want
the base working, the wheel motors need re-numbering to match the
config (7/8/9) via the motor setup routine, not just skipping.

## `Missing motor IDs: 7, 8` on `/dev/ttyACM0` — ports swapped, not dead motors

`/dev/ttyACM0`/`ttyACM1` are assigned in USB plug-in order, so after a
replug or board reset the left-arm+head board and the right-arm+base board
can trade names. bus1 then finds arm ids 1–6 plus wheels 9/10 and reports
the head (7/8) missing. Turning on `skip_missing_motors` here would be
wrong: it would "connect" with the arms crossed.

**Fix applied** in both robot classes: `connect()` first pings the ids
only one bus carries (`_BUS1_ONLY_IDS` / `_BUS2_ONLY_IDS` -- 2-wheel: head
7/8 on bus1, wheels 9/10 on bus2; 3-omniwheel: only wheel 9, since its
wheels reuse 7/8) on *both* ports, and swaps `port1`/`port2` for the session
if they answer only where the other bus belongs. So one dead head or wheel
motor no longer hides a swap. Contradictory or no answers keep the config
ports with a warning. `motor_dashboard.py` does the same before its first
frame. The arms can't be used for this (both are ids 1-6); they follow their
board. Check with `ls -l /dev/serial/by-id/` which board serial is on which ttyACM.

The swap must move `port`, `port_handler`, **and** `sync_reader`/`sync_writer`
(the latter two are built on the port handler in `FeetechMotorsBus.__init__`).
The first version (016a055) swapped only `port_handler`, so every
`sync_read`/`sync_write` went to the *other* board: head 7/8 and wheels 9/10
"unreachable", calibration failing with `Failed to sync read 'Present_Position'
on ids=[1..8]`, and left-arm goals landing on the right arm. Looks exactly like
a flaky power supply -- it isn't. Fixed: all four attributes swap together.

## Diagnosing power: motors drop out / reset mid-run

Each STS3215 reports supply voltage (0.1 V), its own winding current (6.5 mA
steps; reads 0 with torque off -- it doesn't include the electronics), and
error flags (VOLT, SENSOR, TEMP, CURRENT, OVERLOAD).

- `python examples/xlerobot_power_monitor.py` -- read-only, no teleop: polls
  every motor, prints per-bus V / total mA / flags each second, writes a CSV,
  and prints an event with uptime and last readings when a bus goes silent.
  Run it idle to catch a power bank's low-load auto-off.
- `XLEROBOT_POWER_LOG=1 python examples/<teleop>.py` -- same
  telemetry (~20 Hz) from inside the robot class during teleop; logs the
  last good reading before a dropout.

After a real power loss the motors come back with torque OFF (Torque_Enable
isn't persisted) -- that's the tell-tale versus a comms problem. For the supply
side, an inline USB-C PD meter (shows the negotiated profile + min V / peak A)
beats a DC clamp meter (too slow for cut-out transients, but fine for
holding current per board).

### Resolved: bus2 drops out at teleop start (2026-11-27 -> fixed 2026-12-12 by replacing right elbow ID 3)

Reference robot: 2-wheel, Anker SOLIX power bank via USB-C PD, keyboard teleop
with `XLEROBOT_POWER_LOG`. Investigation stopped here; this is the state.

**Known (measured):**
- Teleop crashes a few seconds after start, while the soft start is moving the
  left arm toward its zero pose (shoulder_lift near 90 deg). Reproduced 5+ times.
- It is always **bus2** (right arm IDs 1-6 + wheels 9/10) that stops answering
  (`no status packet` / `Incorrect status packet`). bus1 (the moving arm) has
  never dropped out after the soft start.
- Just before the dropout, bus1 pulses ~1.0-1.25 A (left elbow_flex) and dips to
  11.3-11.4 V. bus2 shows no voltage sag (12.0-12.1 V) and draws 0-150 mA. In the
  last run the held right elbow_flex (ID 3) went 13 -> 72 -> 110 mA in the same
  sample as the 1 A left-arm pulse, then bus2 went silent.
- No USB disconnect in the kernel log during dropouts. The serial adapter
  stays up and only the servos stop answering. bus2 comes back without a replug.
- Swapping power cables between boards: same result. Two different driver
  boards on bus2: same or worse (failed sooner).
- bus2 alone, with no teleop and bus1 idle (`examples/bus_torque_bisect.py`):
  torque on all of IDs 1-6 plus streamed wheel commands, no errors (about 1300
  cycles). IDs 1,2,4,5,6 held 15 s each, clean. ID 3 alone 15 s, clean.
  IDs 1,2,3 held 30 s each, clean.
- **One** bisect run failed: with IDs 1,2,3 held, ID 3 went 44 -> 71 C in about
  8 s, 740 read failures, and the other bus2 motors' voltage dropped to 10.4 V.
  It hasn't been reproduced since. In that run ID 3 sat at 3242. In the clean
  runs it sat at 3240. Its calibrated max is 3239.
- The very first crash (no soft start, both arms jumping to zero) did show a supply
  collapse: bus1 at 1.48 A, then 4.6 V, with bus2 already silent.

**Not known:**
- Whether the bus2 dropouts are the supply (the power bank briefly cutting or
  rebalancing an output when bus1 pulls ~1 A), a ground/return-path problem
  between the two boards, or the right elbow (ID 3) stalling against its hard
  stop. Each fits some of the data. None is proven.
- Whether both boards share one bank output or use separate ones (and whether
  the bank rebalances its ports under load).
- Why the failing bisect run heated ID 3 and the later identical-order runs didn't.
  Hypothesis: the joint rests on its mechanical stop 1-3 ticks past the
  calibrated max, so holding at 3242 makes it stall and at 3240 it stays in
  the dead zone. Not verified.

**Later runs, same evening (measured):**
- Default order (left first): the left arm ramped for several seconds, with bus1 peaking at
  1196 mA and a low of 11.4 V. bus2 kept answering the whole time (≤6 mA, low 11.1 V). bus2
  died near the end of the left ramp, which is when the right arm is due to start. The log
  didn't record stage changes then, so it doesn't prove the right arm had started.
- `XLEROBOT_STARTUP_ORDER=right`: bus2 died about 1.3 s into the power log (`Incorrect
  status packet`). The last good sample, 40 ms before, read 12.1 V and ≤6 mA on bus2. bus1
  was idle (≤6 mA). The user saw the right arm nudge slightly, then the crash.
- So with the right arm moving first, **bus2 still died and bus1 survived**. The left arm
  drawing 1.2 A didn't kill bus2. In both orders, bus2 died when the right arm's own move
  started, or (in the left-first run) around then.
- The arm falling after a crash doesn't show a power loss: `disconnect()` switches torque
  off on the surviving bus (`disable_torque_on_disconnect=True`).
- `motor_dashboard.py` closes its port within 0.5 s of another process opening it, so it
  shouldn't be on the bus mid-run. That hasn't been tested with it closed.

**Bisect with motion, bus2 alone (measured, 3 runs):**
- With all of IDs 1-6 torqued, moving ID 1 (pan) ±300 ticks for 5 s was clean.
- Moving ID 2 (shoulder lift) failed twice, after about 4 s. CORRUPT/timeout hit every
  id, wheels included, and ID 3 had the most failures (33 and 57). Post-mortem: every
  torqued servo still had torque on, so **the servos did not lose power**. Only the replies
  broke. In the second run ID 3 alone stayed silent for 4.1 s while the others answered
  within 0.04 s.
- Moving ID 3 (elbow) alone failed within about 0.3 s. Nothing answered for 5 s, and the
  torque-off writes failed. Whether the servos had power then is unknown.
- During failing moves some reads that passed the checksum showed impossible values
  (ID 2 at 56 C, ID 1 at 44 C, then 28 C again). Feetech's 1-byte checksum lets corrupted
  data through, so V/C values from a failing bus aren't trustworthy.
- Not established: whether it's a cable/connector around ID 2-ID 3-ID 4, the ID 3 servo
  itself, or motor current disturbing the data line (e.g. a bad ground in the chain).

**Cable-flex watch, torque off (measured, 23:33 and 23:39):**
- `bus_torque_bisect.py --watch`: 120 s of the user flexing/pressing the right-arm cables (the arm
  wasn't moved on purpose, but joints 1-4 shifted 190-640 ticks at 68-83 s), then 60 s left alone.
  About 12,000 cycles over IDs 1-6 with **zero communication failures**. So with no motor powered,
  flexing the cables doesn't break the bus.
- Single-sample temperature (up to +11 C) and voltage (down to 10.7 V) blips appear in valid,
  checksummed replies, only on IDs 4-6, never on two ids at once. Most likely the servos' own ADC
  noise, not supply events. Not verified.
- Logs: `debug_logs/20261127_233323_bus_torque_bisect`, `..._233917_...` in the lerobot checkout.

**Culprit found: right elbow servo, bus2 ID 3 (2026-11-28 ~00:05, `examples/bus_experiments.py`).**
Logs: `debug_logs/20261127_235442_*`, `20261127_235742_*`, `20261128_000233_*`, `20261128_000323_*`,
`20261128_000440_*` in the lerobot checkout. Measured:
- Each right-arm servo moved alone (others limp), sine ±300 ticks toward mid: IDs 1, 2, 4, 5, 6 clean
  (13-32 mA, 8-13 % load). **ID 3 failed 4 of 4 times at torque limit ≥20 %**, and was clean only at a
  10 % limit, where it never moved.
- In every ID 3 failure ID 3 never moved (stayed at 3240-3243). Its current rose to 0.1-0.2 A at
  13-18 % load, then jumped to **1.9-2.3 A in one ~10 ms sample**. Within that ~10 ms **every bus2 servo's
  voltage fell from 12 V to 4-6 V together**. Then the whole bus was silent 17-60 s and needed a power
  cycle. ID 3 came back with torque off (it rebooted).
- **ID 3 torque on, holding still with no motion (2 trials):** ID 3 answered 0 of ~320 reads. Every other
  servo's replies had bit errors (15-25 %), with 135-162 UART framing errors and no voltage drop.
  Afterwards ID 3 was at 41 C, the others at 27-29 C. At 23:05 the same hold was clean, so it's getting worse.
- Control, the healthy LEFT elbow (bus1 ID 3), same motions: moved normally, up to 960 mA at 23 % load,
  clean. The right shoulder lift (ID 2) moving with all servos on was clean today (it failed twice at
  23:05 with ID 3 holding).
- Right arm with ID 3 torque off, IDs 1, 2, 4, 5, 6 on, single and combined moves (6 trials): clean, no voltage drop.
- Conclusion: ID 3 alone causes both failure modes. With torque on, it jams the data line (power kept).
  When driven, it draws ~2 A at low load, and the bus2 supply collapses to ~5 V. Not known: whether the
  fault is the motor, the driver or the MCU (needs opening it or a swap). Not yet confirmed by swapping
  the servo (e.g. left↔right elbow).

**Status 2026-11-28 00:20: waiting for a spare servo.** Faulty part: **right arm, motor ID 3
(`right_arm_elbow_flex`, STS3215 12 V)**. The arms had been at a hackathon and handled roughly beforehand.
- Meanwhile: left-arm-only teleop works (user-confirmed, Joy-Con):
  `XLEROBOT_DISABLE_RIGHT_ARM=1 XLEROBOT_DISABLE_BASE=1 python examples/7_xlerobot_2wheels_teleop_joycon.py`
  (`DISABLE_BASE` because wheels 9/10 stopped answering at ~23:19 -- cable/power not checked yet).
- When replacing: give the new servo ID 3 at 1 Mbps before installing it (connect it alone to the board and run
  `lerobot-setup-motors` / the robot's `setup_motors()`, or Feetech's tool). Install it, then recalibrate the
  right arm (answer `c` at the calibration prompt). Then check it with
  `python examples/bus_experiments.py --preset control --preset single` -- every trial should be clean.
- Re-test the supply after that: a healthy servo can draw ~2.7 A at stall. If teleop still collapses bus2 to
  ~5 V, the power bank / PD trigger is the second culprit (see below).

**Second suspect, not confirmed: the bus2 supply can't deliver ~2 A.** It falls to ~5 V (a USB-PD
fallback level), and recovery sometimes needs several power cycles. The first crash of the day showed
bus1 at 1.48 A, then 4.6 V. A healthy STS3215 can draw ~2.7 A at stall, so this would trip on healthy
servos too. Untested with a healthy servo pulling ~2 A (e.g. one stalled against a hand).

**Cross-check, 2026-12-09: the XLeRobot Field Guide** (`docs/field_guide_lessons.md`, section 1) reports
the same fault on another robot: right `elbow_flex` gearbox friction, high current at low load, servo
heating, the arm drooping and recovering. They also blamed the supply and an adapter board first, and fixed
it by replacing the servo. Their supply held 12.3 V during the fault (12 V mains). They also found the power
station's USB-C ports too weak and used its 12 V car socket (10 A) instead. This corroborates both suspects
here but proves nothing about our robot. Steps from their guide that need no spare:
- Torque off, turn the right elbow by hand and compare it with the left elbow (a healthy one turns freely).
- Compare the two elbows' temperatures at rest, read on a quiet bus. Their bad joint was 12-17 C hotter.
Their caveat: temperatures read on a busy bus can be garbage ("150 C"). Our "ID 3 44 -> 71 C" reading
(11-27, 740 read errors) is unconfirmed for that reason.
After the swap, run from a 12 V supply that can't fold back to 5 V (the bank's 12 V car socket or a
12 V >= 10 A brick). Never raise `Overload_Torque`/`Torque_Limit` to hide a droop.

**Re-test 2026-12-09** (original ID 3 still fitted, USB-C PD power bank, arms cold after 11 days off;
logs `debug_logs/20261209_222552_*` and `20261209_222608_*` in the lerobot checkout). Measured:
- At rest, torque off: all 12 arm servos and both head servos answer, 11.9-12.2 V, 26-29 C. Right elbow 27 C,
  left elbow 28 C. Wheels 9/10 still don't answer.
- Hand test (user): the right elbow turns the same as the left, with no stiffness felt.
- Control, LEFT elbow (bus1 ID 3) driven alone: clean, peak 936 mA, at most 0.5 V dip.
- RIGHT elbow (bus2 ID 3) driven alone: **failed again, in 0.4 s**. ID 3 never moved (3240 throughout, goal
  3240 -> 3211). Its current rose 78 -> 156 mA and its load 10 -> 14 %. Within the next ~15 ms ID 1 read
  **4.4 V**, then the whole bus went silent. It needed a power cycle (back after 16.9 s) and ID 3 came back
  with torque off. No kernel USB messages.
- So the fault survived 11 days' rest, starting cold. It is the same signature as 11-27.
- Every other motor moved alone (+-300 ticks toward mid, only the mover torqued), all clean, no V drop:
  left 1-6 + head 7/8 (`20261209_222933_*`), right 1, 2, 4, 5, 6 (`20261209_223052_*`). Peaks 13-46 mA,
  except the left elbow at 904 mA. Following lag was 19-28 ticks, except **left wrist_roll (bus1 ID 5) at 191
  ticks** (13 mA, 10 % load); the right wrist_roll lagged 20. Cause unknown; not a fault yet, worth watching.
Interpretation (not proven): a free joint by hand plus no motion at low current, then a sudden supply collapse,
fits an electrical fault inside ID 3 (motor or driver) better than the gearbox friction in the Field Guide
case. "Feel" misled the Field Guide team twice, though. Either way: replace ID 3.

**2026-12-12: ID 3 replaced** with a spare. The user set ID 3 in a web servo tool. Read back: ID 3, 1 Mbps,
model 777, fw 3.10, position mode. It came with lerobot's *gripper* protection values (Max_Torque 500,
Protection_Current 250, Overload_Torque 25), which nothing resets. I rewrote them to the elbow values
(1000 / 310 / 80) with Lock 0 -> write -> Lock 1. Its replies are flaky right after EEPROM writes (timeouts,
one truncated packet), so check results and reread. Still to do: calibration. Its EEPROM limits 548-2047 are
left over and it sits at ~2680, so torque-on before calibration would jump it ~56 deg to 2047.
- Wiggle test after the swap, every motor alone except the new ID 3: all 13 clean (`debug_logs/20261212_1958*`,
  `20261212_1959*`).
- The left wrist_roll lag (191 on 12-09, 119 today) is explained: its calibration range is only 2042-2243
  (~18 deg; the right one is 1082-3236), so the servo's own position limits clamp it. It's a bad calibration,
  not a hardware fault. Turn wrist_roll through its full range when recalibrating.
- Wheels 9/10 still don't answer.

**2026-12-12, after calibration (USB-C PD supply):** the new ID 3 limits match the calibration file (852-3054),
and both wrist_rolls now span 0-4095. New ID 3: moved alone clean (peak 110 mA), held clean (110 mA), and moved
with the whole right arm clean (143 mA), with no voltage dip (`debug_logs/20261212_201529_*`). Wheels 9/10
answer again (they had simply been unplugged since 11-27, per the user) and spin both ways at
300 steps/s with their wheels off the floor: ~50 deg in 2 s each way, 26-46 mA, >= 11.8 V, no read errors.
**Bench tests pass, and full Joy-Con teleop works (user-confirmed 2026-12-12).** Not done: the 12 V car-socket
supply test. Keep it in mind if dropouts return under heavy load.

**Unexplained:** between 23:45 and 23:50 bus2 went fully silent with no torque and no motion. The servos
came back cooler after a power cycle. Possibly the bank's output switching off at low load. Not tested.

**Next tests, if picked up again:**
- `bus_torque_bisect.py --watch --hold 120`: torque off. Move the arm by hand and flex
  each cable. If it fails without any motor powered, it's a cable, connector or servo board.
- `bus_torque_bisect.py --port <bus2> --hold 8 --wiggle 1 2 3 4 5 6` moves each right-arm
  servo in turn (toward mid-range, never into an end stop). If the bus fails, its post-mortem
  reads Torque_Enable back. If every torqued servo comes back with torque OFF, they lost
  power (supply). If torque is still on, only the data was lost (cable/servo). If one servo
  comes back off, suspect that servo.
- Run teleop with a different 12 V supply (bench PSU or a 5 A+ brick). If it
  stops failing, it's the supply.
- (done, see above) `XLEROBOT_STARTUP_ORDER=right` (the right arm moves first). If bus2 now
  survives and bus1 dies, the moving arm's current is what knocks out the
  *other* bus. That points to the supply or ground, not a specific servo.
- Two `bus_torque_bisect.py` runs at once: `--wiggle 2` on the left bus while
  the right bus is watched (cross-bus test, never run).

**Mitigations already in code (both robot classes):**
- `robots/xlerobot/slew_limit.py`: arm/head goals ramp instead of jumping. At
  startup it moves at 30 units/s, one group at a time (`XLEROBOT_STARTUP_ORDER`
  left/right/together). After that it caps at 90 units/s. Tune with
  `XLEROBOT_STARTUP_SPEED` / `XLEROBOT_ARM_MAX_SPEED` (0 = off).
- `disconnect()` is best effort: a dead bus is logged, both ports still close,
  and only the original error is raised.
- `examples/bus_torque_bisect.py`: enables torque one motor at a time
  (holding position), polls the bus at 50 Hz, and names the motor whose
  torque-on breaks it. `--wiggle ID` moves one motor. Aborts a hold at 60 C.

## `Failed to write 'Torque_Enable' on id_=N ... There is no status packet!` on connect

**Symptom** (after the calibration prompt, before teleop starts):
```
[MAIN] Failed to connect to robot: Failed to write 'Torque_Enable' on id_=2 with '1' after 1 tries. [TxRxResult] There is no status packet!
```
Seen on the 2-wheel robot with right-arm id 2 right after id 1 energized:
all motors pinged fine with healthy voltage (~12 V) straight afterwards.
It's a single dropped reply, and upstream `enable_torque()` defaults to
one try, so it aborted the whole connect.

**Fix applied** in both robot classes: `configure()` calls
`enable_torque(..., num_retry=3)`. If it still fails on the **same id
every run**, that's not random — check the daisy-chain cable/connector
going into that motor (it drops packets when the upstream motor starts
drawing current). To see which motors answer and their torque state,
ping ids 1–12 on each port with `scservo_sdk` (`ping`, then read address
62 = voltage, 40 = Torque_Enable).

## `software/src/robots/xlerobot*` showing as deleted in the main Xlerobot repo

The main `Xlerobot` repo's working tree can show
`software/src/robots/xlerobot/`, `xlerobot_2wheels/`, `xlerobot_mecanum/`
as deleted (uncommitted) while teleop still works fine — because Python
actually imports `lerobot.robots.xlerobot` from wherever `lerobot` was
`pip install -e .`'d from (a separate checkout), not from the Xlerobot
repo itself. Harmless as long as that separate `lerobot` checkout still
has the robot class files (this repo's `payload/robots/xlerobot/` is
exactly that — drop it into `<lerobot_checkout>/src/lerobot/robots/xlerobot/`).
If the deletion in the Xlerobot repo was unintentional, `git checkout --
software/src/robots/` there restores it.

## Joy-Con "not connected" even though paired

Joy-Cons disconnect from Bluetooth when idle — pairing is persistent,
the live connection is not. Reconnect each session with
`bluetoothctl connect <mac>` or by pressing a button on the controller.
This is expected behavior, not a bug.

## Docs reference `joycon_test_read.py`, actual file is `joycon_test_read_CN.py`

The upstream XLeRobot docs mention `joycon_test_read.py` for the
connectivity sanity check; the file that actually exists (Chinese
comments, English output) is `joycon_test_read_CN.py`. Use that one.

## 2-wheel base: wheels don't drive / left arm + head misconfigured

Applies to the `xlerobot_2wheels` (differential drive) variant, wheels
IDs 9 (left) and 10 (right) on `bus2` / `/dev/ttyACM1`.

Two bugs in upstream XLeRobot's `xlerobot_2wheels.py` `configure()`,
both fixed in `payload/robots/xlerobot_2wheels/xlerobot_2wheels.py`:

- It called `self.bus2.configure_motors()` twice and never configured
  `bus1` (left arm + head). Now configures `bus1` and `bus2`.
- `self.bus2.enable_torque()` also tried to set the Lock register on the
  wheel motors, which run in velocity mode and don't support it. Torque
  is now enabled for the right-arm motors only on `bus2` (also applied to
  the 3-omniwheel `xlerobot.py`, whose wheels are configured the same way).

The 2-wheel class and its examples import `precise_sleep` from
`lerobot.utils.robot_utils`, which lerobot <=0.4.1 doesn't have —
`install.sh` appends a `precise_sleep = busy_wait` alias if it's missing.
