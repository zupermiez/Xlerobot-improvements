# Lessons from the XLeRobot Field Guide

Source: <https://github.com/ginagina19992023/xlerobot-field-guide> (README.md, read 2026-12-09),
written by a team that ran an XLeRobot for about two months: VR teleop, dataset recording, cloud
training, and running a policy on a Jetson. Section numbers below (§) refer to their README; read the
original for the full story.

**How to treat this file.** Everything here was measured on *their* robot: a 3-omniwheel base,
Quest VR teleop, a Jetson Orin Nano, a 12 V mains supply, LeRobot 0.6.2. We run a 2-wheel base,
Joy-Con/keyboard teleop, a laptop, a USB-C PD power bank and LeRobot 0.4.1. A lesson is a lead to
check, not a fact about our robot, until we measure it here. Where we did check, it says so.

---

## 1. Applies now: the bus2 fault and the servo replacement

### Their right elbow failed the same way (§6.4)

Their right `elbow_flex` had internal gearbox friction. The servo fought friction plus gravity, drew
several times normal current, heated up, tripped its own overload protection (`Overload_Torque` 80 %
for `Protection_Time` 2 s), dropped the arm, recovered, and repeated. Likely origin: the arm had been
driven against its mechanical stop many times. `elbow_flex` carries the longest lever, so it fails
first. It took them four hours to identify and five minutes to swap. Their wrong turns were ours too:
"the power supply is too weak", then "the adapter board is faulty" (one board was bad, but the
dropouts continued while the bad joint was installed).

Their measurements (raw units):

| | Healthy arm | Failing servo | After replacement |
|---|---|---|---|
| Current, mid-range | 0-10 | 172-233 | 0-6 |
| Temperature over one sweep | 31 C flat | 33 -> 49 C | 33 C flat |
| Holding the home pose 9 s | 33 C | 34 -> 60 C | - |

Ours (known_issues.md, "Open: bus2 drops out"): right elbow bus2 ID 3, ~2 A at low load, bus2
collapses to 4-6 V, the other servos clean. Same joint, same signature (high current at low load).
**Outcome here (measured, 2026-12-09/12):** the hand test found our right elbow turned as freely as the left,
so it was not gearbox friction like theirs. The servo never moved, then jumped to ~2 A and the bus fell to 4.4 V,
which looks electrical (motor or driver; not opened). **Replacing the servo fixed it:** the new ID 3 runs clean
on the same USB-C PD supply, and full Joy-Con teleop works. The same symptom can have a different cause, so do
the hand test before assuming friction.

**Their diagnosis order. Steps 1-2 need no spare and no software:**
1. Torque off, turn the joint by hand, and compare it with the same joint on the other arm.
   A healthy servo turns freely. The comparison is worth more than any absolute judgement.
2. Compare temperatures at rest. A joint 12-17 C hotter than its twin has been doing work it shouldn't.
3. Measure current over a slow sweep (their `joint_friction.py`). Resistance at particular angles
   suggests a pinched cable; resistance everywhere suggests the bearing or gearbox.
4. Take the servo off the arm and turn the output shaft alone.
5. Verify the fix with the same measurement, not by feel ("feel was wrong twice").

### Never raise `Overload_Torque` or `Torque_Limit` to stop a joint drooping (§6.4, rule 4)

The servo is protecting itself. Masking it burns the motor and hides the fault.

### Temperature readings from a busy bus can be garbage (§6.5)

They saw "150 C" on a servo that read 33 C minutes later. Trust temperatures read on a quiet bus.
For us: the 2026-11-27 reading "ID 3 44 -> 71 C" came with 740 read errors, so treat it as unconfirmed.
The 41 C vs 27-29 C reading after the hold trial was taken afterwards, on a quiet bus.

### Power: their USB-C supply was not enough (§4.1)

- Powering the arms from the power station's **USB-C ports was not enough**. A proper 12 V mains
  supply fixed it. On their Anker SOLIX C300X they used the **car socket (12 V, 10 A, 120 W)**; the
  USB-A ports (12 W) are nowhere near enough.
- How to tell a brownout from a seizing gearbox: **a brownout drops the voltage, a seizing gearbox
  doesn't.** Read servo voltage while the fault happens. Theirs stayed at 12.3 V with the bad joint
  installed (on mains), moving by at most 0.2 V with all wheels driven.
- Realistic budget: about 120 W for two arms plus base. "12 servos x 2 A = 24 A" assumes every servo
  stalls at once and sent them shopping for hardware they didn't need.
- Arms plus computer drew 40-60 W for them.
- Never above 12 V: these are 12 V servos.
- Extra devices (pumps, speakers, microcontrollers) get their own rail via a DC-DC converter rated
  at least 5 V / 3 A.
- Power off before connecting or disconnecting a servo chain.

For us (hypothesis, not tested): our bus2 runs on an Anker SOLIX through USB-C PD and fell to ~5 V
(a PD fallback level) when ID 3 pulled ~2 A. A friction-stalled servo on a stiff 12 V supply (theirs)
keeps the voltage. On a PD supply that folds back (ours?) the whole bus browns out. That would make
both suspects real at once. Test: after the swap, run on the power bank's 12 V car socket or a
12 V >= 10 A brick and rerun `bus_experiments.py`.
**Status 2026-12-12:** with a healthy servo, the PD supply has held so far. The car-socket test hasn't been
done. Use the car socket, or a stiff 12 V supply, if dropouts come back under heavy load (stalls, both arms at once).

### Replacing a servo (§4.2, §7.1, §13)

- **A new STS3215 ships as ID 1.** On a chain that already has an ID 1, both answer every packet,
  replies come back corrupt (`COMM_RX_CORRUPT`) and both become unreachable. Set the ID with the
  new servo **alone** on the board.
- **EEPROM writes need the `Lock` register (55) opened.** With `Lock = 1`, writes to ID, offset,
  limits or mode are accepted and even read back correctly, but only from RAM, and vanish at the next
  power-off. Sequence: `Lock = 0` -> write -> `Lock = 1` -> **power cycle** -> read again.
  (Checked in our LeRobot 0.4.1 code: `setup_motor()` disables torque through the Feetech
  `_disable_torque()`, which writes `Lock = 0` first. A hand-rolled script must do it itself.)
- Talk to STS3215 with protocol 0. Protocol 1 reads two-byte registers in the wrong byte order:
  positions outside 0-4095, torque limit 59395, model 2307 instead of 777.
- Recalibrate the arm afterwards:
  - **Type `c`, then ENTER.** ENTER alone writes the old file back and exits in ~20 s. If it
    never asked you to move the joints, it didn't calibrate.
  - **Put every joint at mid-travel before the first prompt**, `shoulder_lift` especially. Otherwise
    the sensor wraps during the sweep, the range is stored as 0-4095, and the arm stalls against its stop.
  - Sanity check: left and right spans agree within a few percent (`wrist_roll` is a full turn by design).
  - **Back up `~/.cache/huggingface/lerobot/calibration/` before recalibrating.**
- Data recorded before and after a servo swap belong to separate dataset groups.
- **Learned here (2026-12-12): check a spare's protection registers against its twin before fitting it.**
  Our spare came with lerobot's *gripper* values (Max_Torque 500, Protection_Current 250, Overload_Torque 25)
  instead of the arm values (1000 / 310 / 80). Nothing resets them, and as an elbow it would have been
  half-strength and kept tripping. Its leftover position limits also mean: **never torque a servo on before
  calibrating it**, or it snaps to the nearest limit (ours would have jumped ~56 deg).
- **Feetech replies can time out or come back truncated right after an EEPROM write**, even when the write
  worked. Check every result code, and reread before trusting a value. A failed read returns 0 in scservo_sdk.

---

## 2. Rules for AI agents working on this robot (§18)

These came from faults the assistants caused on their robot:

1. **Never open a serial port on your own while the robot may be in use**, even read-only. An
   assistant opened a bus mid-recording and both arms fell. Ask the user first, and check nothing
   else holds the port (`fuser /dev/ttyACM*` or scan `/proc/*/fd`).
2. Measurements beat files. Files that agree may share one wrong ancestor (their CAD files all had
   12 mm screw spacing; the robot had 10 mm).
3. Don't "fix" a shared layer to cure one consumer (it scrambled their recording mapping).
4. Ask the operator a direct question instead of inferring from pixels or verbal reports.
   Settle direction signs by moving the real arm one axis at a time with a person watching.
5. A self-built measurement tool isn't ground truth until its own assumptions are checked.
6. Restate numbers and their physical meaning, with a prediction, before changing limits or CAD.
7. Never present your own inference as something the operator said.
8. In every status note, separate "code changed", "tested offline" and "verified on the robot".
9. Check which copy of a file actually runs (resolve imports at runtime). They had four copies of one
   teleoperator.
10. Keep one current-status file that wins over older notes, and correct it in place (for us:
    `docs/known_issues.md`).

---

## 3. Useful later

### Buses and ports (§6.1, §6.2)

- Identify buses by which servos answer, never by `/dev/ttyACM*` (we do this already). Crossed ports
  load one arm's calibration onto the other with torque on: the arm jumps to a wildly wrong pose.
- One program per bus. Collisions look like hardware faults: `Port is in use!`,
  `device reports readiness to read but returned no data`, or silently wrong readings. Their poller
  read every 5 s and killed a 30 Hz recording 37 s in. A child process that died holding a port looked
  like unpowered servos. Their fix: every bus script refuses to start if another process holds the
  port. (Ours: `motor_dashboard.py` steps aside but only checks every 0.5 s; teleop doesn't check.)

### Base safety (§14.4)

- Wheel speed is latched in the servo. If the program dies, the base keeps rolling.
- Zero the wheels **before** disconnecting the bus they're on (our `disconnect()` already does).
- Python's default SIGTERM handling skips `finally` blocks: add a handler.
- `kill -9` bypasses everything: they ran an external watchdog that zeroes the wheels when teleop
  disappears.
- For us: our wheels are on bus2, the bus that drops out, so software can't stop them after a bus2
  dropout. Wheels off the floor until bus2 is fixed.
- First powered base test: wheels off the floor, speed capped (they used 0.05 m/s).
- Don't assume wheel order or stick directions; check them on the real robot.

### Motion safety (§9.5, §14)

- Their incident: an arm struck a bystander. Their VR mapping drifted, so the operator pressed
  "reset". Reset sent both arms to the all-zero pose (the midpoint of every joint, so both arms fly
  open) on a recording route with **no per-step motion cap**. The operator also thought the session
  had ended: no sound, and the arms were still but powered during a video encode.
- Every route that moves the arms needs a motion cap, recording included. For us that's the slew
  limiter (`XLEROBOT_ARM_MAX_SPEED`, default 90 units/s). Our Home button also goes to zero; keep the
  cap on (never 0) whenever people are near.
- Stopping releases torque and the arms drop: hold or lower them first.
- A still arm is not a finished session: stiff = powered and will move again, limp = finished.
- Bystanders stay out of reach, including during pauses.
- The only real e-stop is pulling the 12 V supply (USB carries data only; servos keep their last
  command). Keep the plugs on a switched strip within reach. A software e-stop takes hundreds of ms
  to seconds. Ctrl-C stops at an unpredictable point.

### Heat and gripper (§6.5, §8.6)

- Teleop that powers the arms before any input arrives holds them against gravity and heats them.
- A gripper commanded past its mechanical stop is a stalled motor (theirs hit 61 C), and the
  recorded action then doesn't describe what the gripper did. Measure real open/close travel and put
  the end points in config.

### Head (§4.3)

- Head servos must be in position mode. In velocity mode pan spins continuously and winds the camera
  cable around the mount. (Ours: `configure()` sets head motors to position mode.)
- Set pan limits from the camera cable's slack, not the mechanism. Remember the EEPROM Lock.

### Kinematics (§7.2, §7.3)

- Their upstream `SO101Kinematics` forward and inverse kinematics were not inverses (up to 196 mm
  error). Round-trip test ours (`model/SO101Robot.py`) before trusting any position in metres.
- Recalibrating invalidates everything measured through it (table height, gripper ends, signs).
- Upstream recording has no table floor. They measured table height with the limp arm (gripper tip on
  the table, hanging straight down) and used it as the wrist's `z_min`.

### Cameras (§6.3)

- `/dev/videoN` changes between boots: use `/dev/v4l/by-path/...`. `by-id` fails when two cameras
  share a serial. Decide left/right by moving one wrist and watching which image moves.
- **Force MJPG.** In YUYV the third camera on a USB 2.0 hub silently never delivers a frame.
- Three cameras at 640x480@30 on one USB 2.0 hub failed. Wrists at 640x480@30 plus the head at
  424x240@30 worked (~27 Hz).
- Use a powered USB hub (cameras dropped off `lsusb` on bus power).
- Only one program can hold a camera; a viewer left open blocks recording.

### Recording (§9, §10)

- **Record 2 episodes, verify they load, then record the real batch.** A killed recording leaves
  mp4s, `meta/` and a parquet with no footer: it looks complete and can't be read.
- Stop through the recorder's own stop, never a kill (a kill truncates data and leaves torque on).
  Wait through "saving".
- Pick `use_degrees` once and use it on every route (teleop, record, replay, inference). Datasets in
  different units can't be mixed.
- One task sentence per dataset, fixed to the character, from a fixed list. The policy must get the
  same sentence at inference.
- Dataset name can't be reused. Upload only datasets that passed verification.
- `batch_encoding_size > 1` crashed at session end for them; they used 1.
- Hardware config is part of the dataset's identity: new servo, gripper, units or camera pose = new
  group.
- Keep the head camera pose identical across sessions (save a preset and a reference photo).
- What quietly ruins data: moving head camera, varying start pose, long motionless stretches, many
  clamped frames, a hand moving the object, mixed technique, too few object positions.
- Pin one LeRobot version for a whole data collection.
- `--robot.id` selects the calibration file: use the same id for calibrate, teleop, record and run.

### Training and running a model (§11, §12)

- Don't train on a Jetson-class machine; rent a GPU. Passes over the data = steps x batch / frames.
- On the GPU machine, **install torch first, then LeRobot**, and check `torch.cuda.is_available()`.
- `--policy.scheduler_decay_steps` = `--steps`; `--dataset.eval_split=0`; keep several checkpoints
  and pick by physical trials, not loss; `tee` the log; Terminate the pod, not Stop.
- Other people's XLeRobot checkpoints didn't transfer (their calibration, units and camera names).
- Put a safety layer between model and servos: reject NaN, mask base and head, clamp to joint limits,
  cap per-step motion, check the FK hand position against a workspace box, reject stale frames.
- Replay a recorded demo through the same path before blaming the model: it tells a changed robot
  from a bad model.
- "Tracks the cup but closes in mid-air" was regression to the mean: exaggerate the key correction in
  every demo; consistency beats quantity.
- CPU inference was 16x slower than GPU (2.4 s vs 146 ms per frame for SmolVLA), so every frame went
  stale.

---

## 4. Already covered in this repo

Port-swap detection by IDs; one-program-per-bus (partly, see above); arm soft start and speed cap
(`slew_limit.py`); wheels stopped before the buses close; head in position mode; every run logged to
`debug_logs/`; `known_issues.md` as the single status file with measured facts separated from
hypotheses.
