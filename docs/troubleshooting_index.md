# Troubleshooting index: start here when something breaks

One row per symptom, so you can search for the error text or the behaviour:

```bash
grep -niE "status packet|droop" ../Xlerobot-improvements/docs/troubleshooting_index.md   # from lerobot/
```

**Agents:**

1. Read the last run first: `debug_logs/index.tsv`, then that run's `console.txt` (robot faults are logged on the robot laptop).
2. Search here with a short, distinctive part of the message. No hit? Search all of `docs/`.
3. Pick the check that will tell you most. **Checks need no fixed order, and nothing has to be tried offline first.** The
   `Touches` label only says what the check involves.
4. Evidence other than `ours` is a lead, not a diagnosis: confirm it on our robot before fixing anything.
5. After solving something, update this file (see the end).

| `Touches` | Meaning |
|---|---|
| `none` | Logs, code, settings, Bluetooth, cameras. Just do it |
| `bus` | Opens a motor port. Ask the user first; nothing else may hold it (`fuser /dev/ttyACM*`, stop `xlerobot-remote-host`) |
| `limp` | Opens a motor port and turns torque off: **raised arms drop**. Ask first, and have the arms resting |
| `moves` | Moves the arms or wheels. Ask first, people clear, wheels off the floor for wheel tests |
| `hands` | The user does it: cables, power, turning a joint |

| `Evidence` | Meaning |
|---|---|
| `ours` | Seen or confirmed on our robot, or in our code |
| `data` | Another team measured it |
| `said` | Another team reported it, no data |
| `idea` | Hypothesis |

Sources: KI = [known_issues.md](known_issues.md), FG = [field_guide_lessons.md](field_guide_lessons.md), CF =
[community_findings.md](community_findings.md), RT = [remote_teleop.md](remote_teleop.md), JC =
[joycon_teleop_setup.md](joycon_teleop_setup.md). Tools are in `examples/` of the lerobot checkout.

## Connecting to the motors

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| `Missing motor IDs: 7, 8` on `/dev/ttyACM0` | `ls -l /dev/serial/by-id/`; look for the port-swap warning in the console | none | Boards swapped names after a replug -> the class swaps them itself; update it if not. Don't use `skip_missing_motors` for this | ours | KI "ports swapped" |
| `Missing motor IDs` for 9 or 10 | Are the wheel cables plugged in? | hands | Ours were simply unplugged -> plug in, or `XLEROBOT_DISABLE_BASE=1` | ours | KI bus2 |
| `motor check failed`, other IDs missing | `servo_scan.py <port>` | bus | Wrong ID, wrong baud, broken chain or dead servo -> fix the first missing one in the chain | ours | KI "Missing/renumbered" |
| Several new servos, garbled replies, `COMM_RX_CORRUPT` | Connect one servo alone, `servo_scan.py` | bus | New servos all ship as ID 1 -> set IDs one at a time | data | FG 1 |
| `Failed to write 'Torque_Enable'` + `There is no status packet` | Same ID every run? Compare consoles | none | Random ID: lost reply, retried 3x. Same ID: cable or connector into that motor | ours | KI "Torque_Enable" |
| `Port is in use!` / `device reports readiness to read but returned no data` | `fuser /dev/ttyACM*`; `systemctl --user status xlerobot-remote-host` | none | Two programs on one bus -> stop one that you or the user started | ours, data | FG 3 |
| `Permission denied: '/dev/ttyACM0'` | `groups` | none | User isn't in `dialout` -> add, log in again | ours | lerobot CLAUDE.md |
| Head and wheels "unreachable", left-arm goals move the right arm | Is `sync_reader`/`sync_writer` swapped along with the port? | none | Half-done port swap in old code -> update the robot class | ours | KI "ports swapped" |
| Left arm and head ignore settings | Compare `configure()` with the payload | none | Upstream configured bus2 twice and never bus1 -> use our class | ours | KI "2-wheel base" |
| Third wheel motor missing on a 2-wheel robot | Which script is running? | none | 3-omniwheel class -> use the `xlerobot_2wheels` scripts | ours | lerobot CLAUDE.md |

## Dropouts while running

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| `Failed to sync read 'Present_Position' on ids=[7, 8]`, `Incorrect status packet!` | Is it a warning or a crash? | none | Weak head wiring, already soft-fails -> if frequent, check the cable to 7/8 | ours | KI "Head motors" |
| `Failed to sync read 'Present_Position'` on arm IDs, once | Did all motors answer afterwards? | none | Lost packet; arm reads have no retry in `get_observation` -> port upstream #172 | ours, data | CF 1 |
| Whole bus silent, seconds after teleop starts | `bus_torque_bisect.py`: names the motor whose torque breaks the bus | moves | One faulty servo jamming the bus (ours: right elbow ID 3) -> replace it | ours | KI bus2 |
| Same, and you want to rule out cables | `bus_torque_bisect.py --watch --hold 120`, flex each cable | limp | Fails with torque off -> cable, connector or a servo's board | ours | KI bus2 |
| Motors come back with torque **off** | `XLEROBOT_POWER_LOG=1` run, read `power.csv` | none | They lost power, not data -> supply or a shorting servo | ours | KI "Diagnosing power" |
| Motors come back with torque still **on** | Post-mortem of `bus_torque_bisect.py` | bus | Only data was lost -> cable or servo electronics | ours | KI bus2 |
| Voltage falls to 4-6 V when arms move | `xlerobot_power_monitor.py`; which motor's current rose just before? | bus | Faulty servo, or USB-C PD folding back -> test the servo, then try the 12 V 10 A car socket | ours, data | KI bus2, CF 4 |
| Bus reads about 4.9 V all the time, arms weak | Is 12 V on? | hands | Only USB power left -> reconnect or reset 12 V | said | CF 4 |
| Bus silent while idle, back after a power cycle | Does it happen again under a small load? | hands | Power bank's low-load auto-off | idea | KI "Unexplained" |
| Laptop or Pi reports undervoltage when servos move | Separate supplies; try a USB isolator | hands | Ground loop | idea | CF 4 |
| `/dev/ttyACM1` becomes `ttyACM2` | `journalctl -k`, look for USB lines at that time | none | USB re-enumerated -> remote host recovers itself; local teleop needs a restart | ours | RT "goes wrong" |

## Arms

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| Joint sags, recovers, sags again | Turn it by hand, compare with the other arm's twin | hands | Overload protection from gearbox friction -> replace the servo. **Never raise the limits** | data | FG 1 |
| Joint doesn't move, current rises | Compare with its twin: `bus_experiments.py -t "move=3 limit=200"` | moves | Stuck or faulty servo. Current alone misleads: ours failed at 78-156 mA, a healthy one peaks at 940 mA | ours | CF 2 |
| Joint goes weak after about 2 s of load | Load above 80 %? | bus | Overload latch: 20 % output until a new goal is sent -> lighten the load, send a goal | data | CF 5 |
| Arm drops a bit further each time it's held | Is the goal being reset to the present position? | none | -> Keep the original goal | data | CF 5 |
| Joint stops far short, small current | Compare calibrated range with its twin | none | Calibration range too small (our left wrist_roll: 18 deg) -> recalibrate | ours | KI bus2 |
| Joint range saved as 0-4095 (not wrist_roll) | Read the calibration file | none | Encoder wrapped -> recalibrate from mid-travel | data | FG 1 |
| Calibration finished in seconds, nothing changed | Was plain ENTER pressed? | none | ENTER reloads the old file -> answer `c` | data | FG 1 |
| Arm snaps on first torque after a servo swap | `servo_scan.py`: old position limits left over? | bus | -> Calibrate before the first torque-on | ours | KI bus2 |
| New servo is weak or keeps tripping | `servo_scan.py`, compare protection values with its twin | bus | Gripper values 500/250/25 instead of 1000/310/80 -> rewrite | ours | KI bus2 |
| Servo settings vanish after power-off | Was `Lock` (55) set to 0 first? | none | -> Lock 0, write, Lock 1, power cycle, read again | data | FG 1 |
| Servo temperature reads 150 C or jumps | Read again on a quiet bus | bus | Garbage reading; the remote host already uses a median | ours, data | FG 1, RT |
| Gripper gets hot or drops things | Is the closed goal past the hard stop? | none | Constant stall -> set the end point a few ticks short | data | FG 3, CF 5 |
| `KeyError: 'left_arm_shoulder_pan.pos'` in `send_action` | Is `max_relative_target` set? | none | Bug in our payload -> leave it `None` or port upstream #170; use `XLEROBOT_ARM_MAX_SPEED` | ours | CF 1 |
| Arm drops when a program ends | - | none | Torque released, by design -> park or support it first | ours | FG 3 |

## Base

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| **Base keeps rolling after a crash** | Cut 12 V now, diagnose later | hands | Wheel speed is latched in the servo -> `stop_base` before closing; wheels ride on bus2 | ours, data | FG 3 |
| Wheels don't turn | `wheel_test.py <port>` | moves | Unplugged, or upstream `configure()` bugs -> use our class | ours | KI "2-wheel base" |
| Forward turns the robot, turning drives it forward | `wheel_test.py <port>` | moves | One wheel mirrored. Upstream #149 flips the left; ours is right without it | said | CF 1 |
| Wheel jumps when switched to velocity mode | Is `Goal_Velocity` zeroed at the switch? | none | Old speed value takes effect -> write 0 first | said | CF 6 |
| Wheel wobbles or slips on its shaft | Check the hub screw | hands | Single-screw hub works loose -> tighten, better hub | said | CF 6 |

## Joy-Cons and remote

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| Joy-Con won't connect or keeps dropping | `joycon_doctor.py` | none | Fixes every cause seen so far | ours | JC |
| `Rejected connection from !bonded device` | `journalctl -u bluetooth` | none | BlueZ refuses unbonded -> doctor sets `ClassicBondedOnly=false` | ours | JC |
| `Permission denied (13)` when pairing | Same log | none | Stale key -> re-pair, hold SYNC | ours | JC |
| `Host is down (112)` | - | hands | Joy-Con asleep -> press a button | ours | JC |
| Connected, but no Joy-Con in `/sys/class/hidraw` | `lsmod`, look for `hid_nintendo` | none | Driver missing, often after a kernel update -> `sudo dkms autoinstall`, `sudo modprobe hid-nintendo` | ours | JC |
| Joy-Con lags on an Intel 8265 laptop | WiFi band | none | Shared 2.4 GHz antenna -> 5 GHz WiFi | ours | lerobot CLAUDE.md |
| `module 'hid' has no attribute 'device'` | Which `hid` is imported? | none | Two `hid` packages -> copy how `joycon_doctor.py` handles both | ours | lerobot CLAUDE.md |
| Remote session disengages by itself | Dashboard events, link age | none | No packets for 1 s, or a Joy-Con dropped -> Engage again | ours | RT "goes wrong" |
| Remote FAULT on the dashboard | Is there a calibration file for this id? | none | Missing calibration needs a person | ours | RT "goes wrong" |

## Cameras, recording and training

| Symptom or exact text | Check | Touches | Likely cause -> fix | Evidence | Source |
|---|---|---|---|---|---|
| `Failed to open OpenCVCamera(/dev/video...)` | `ls -l /dev/v4l/by-path/` | none | Numbers changed, or another program holds it -> stable paths, close viewers | data, said | FG 3, CF 7 |
| Third camera never delivers a frame | Pixel format | none | YUYV fills the USB 2.0 hub -> force MJPG, lower the head resolution | data | FG 3 |
| Dataset looks complete but won't load | `tail -c 4 file.parquet` should print `PAR1` | none | Killed before the footer was written -> small batches with `--resume` | data | CF 8 |
| Recorded arm actions are all 0.0 | Compare action keys with the robot's | none | `left_...` against `left_arm_...` -> remap | said | CF 8 |
| Policy doesn't move | `n_action_steps` against pauses in the demos | none | Too short -> 50-100 | data | CF 8 |
| Policy grabs the wrong object | Swap two objects and retry | moves | It learned positions -> vary them, or remap the instruction | data | CF 8 |
| Policy worked before, fails now | Replay a recorded demo | moves | Replay fails: robot or start pose changed. Works: look at the policy's inputs | data | FG 3 |
| SmolVLA ignores the instruction | Training command | none | `--policy.type=smolvla` leaves vision untrained -> `--policy.path=lerobot/smolvla_base` | said | CF 8 |
| `precise_sleep` import error | `utils/robot_utils.py` | none | lerobot 0.4.1 lacks it -> `install.sh` adds an alias | ours | KI "2-wheel base" |

## After solving a problem

Edit `payload/` and `docs/` in Xlerobot-improvements, not only the live checkout. Then:

1. Add or correct the row here. Use the exact error text, without values that change from run to run.
2. Put the story in `known_issues.md`: what was measured, the `debug_logs/<run>` that proves it, and what is still unknown.
3. Raise the evidence to `ours` only if it was seen on our robot. Say whether the fix was changed, tested offline or verified on the robot.
4. Record dead ends too, one line each:

| Symptom | Tried | Result | Proof |
|---|---|---|---|
| bus2 dropout | Blaming the power bank's over-current limit | Wrong. The right elbow servo was faulty; the same supply works with the new one | KI bus2 |
| bus2 dropout | Turning the elbow by hand to find friction | Felt normal, though the servo was faulty | KI, 2026-12-09 |

## Open work

- Port upstream #170 (`max_relative_target`) and #172 (read retries) into both robot classes.
- 12 V car-socket test with both arms loaded.
- Current-as-torque experiment (CF 2).
