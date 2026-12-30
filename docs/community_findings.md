# Community findings: problems and fixes from other XLeRobot builds

Collected 2026-12-30 from the links in the "XLeRobot community timeline" artifact (34 repos and their issue
trackers, 10 papers, project pages) plus three lift projects found by searching. Our own hardware history is in
[known_issues.md](known_issues.md); the Field Guide has its own page, [field_guide_lessons.md](field_guide_lessons.md).

**Nothing here has been tested on our robot.** Every entry carries an evidence tag:

| Tag | Meaning |
|---|---|
| **[data]** | They published measurements. "Reanalysed" = we computed the number from their raw CSVs |
| **[code]** | Seen in source code or a merged fix |
| **[said]** | Stated in a README, issue or paper without data |
| **[ours]** | Our calculation or inference, not a source's claim |

## 1. Check these first on our robot

1. **`max_relative_target` crashes our payload.** Setting it raises `KeyError: 'left_arm_shoulder_pan.pos'` on the
   first `send_action`: goals are keyed `x.pos`, present positions `x`. An int also gets a `TypeError` from lerobot's
   helper. Reproduced offline on `xlerobot_2wheels.py` with mocked buses; `xlerobot.py` has the same code. We default
   to `None`, so nothing is broken today, but this safety cap doesn't work. Fixed upstream in
   [#170](https://github.com/Vector-Wangel/XLeRobot/pull/170). **[code]**
2. **One lost packet ends a local teleop run.** Our arm `sync_read`s in `get_observation` have no retry (head and wheels
   already soft-fail). Upstream added `num_read_retries = 2`
   ([#172](https://github.com/Vector-Wangel/XLeRobot/pull/172)). Minko82 measured drops in 0.125 % of sync reads against 0.035 %
   of single reads; three tries at a flat 10 ms weren't enough, six with backoff were. **[code] [data]**
3. **Power bank: use the 12 V / 10 A car socket for the arms.** Two teams (*Cutting the Cord* and the Field Guide)
   with Anker SOLIX C300-family stations moved off USB-C for this. See section 4.
4. **Don't copy upstream's left-wheel sign flip** ([#149](https://github.com/Vector-Wangel/XLeRobot/pull/149)) without a
   wheel test. It negates the left wheel, and our payload doesn't. Ours drives correctly, so it would break. **[ours]**

## 2. Motor current as a torque signal

**Short answer: good for detecting contact, stalls and grip. Poor as a torque sensor.**

### What the data shows

Minko82's `xlerobot-pro-data`: STS3215 `right_shoulder_lift`, weight hung 18.6 cm from the joint, held still.
Reanalysed over seconds 60-300 of each run. **[data]**

| Load | Applied torque | Current, raw | Current at 6.5 mA/unit | `Present_Load`, raw |
|---|---|---|---|---|
| 100 g | 0.18 Nm | 1.5 | 10 mA | 50 |
| 300 g | 0.55 Nm | 4.4 | 28 mA | 85 |
| 500 g | 0.91 Nm | 6.9 | 45 mA | 120 |
| 700 g | 1.28 Nm | 20.2 | 131 mA | 179 |
| 900 g | 1.64 Nm | 26.8 | 174 mA | 206 |

Applied torque is the hung weight only; it leaves out the arm's own weight.

- **Few counts at low load.** 100-500 g spans about 5 raw units, and the curve bends sharply after 500 g.
  `Present_Load` has far more resolution and is closer to linear (R² 0.97 against 0.94). Log both.
- **Current depends on direction.** Same joint, unloaded, same speed: **raising 18.5 raw, lowering 0.2 raw**
  (load 193 against 5). Elbow with 366 g: 63.5 against 2.4. When gravity helps, the reading is near zero whatever the
  arm carries. Reanalysed from `B1/`.
- **No sign.** Current was never negative in those slew logs. Take direction from `Present_Load` bit 10 or from motion.
- **It drifts.** The 500 g run averaged 6.9 early and 9.9 over the whole run, while warming from 33 to 48 C. Three
  366 g repeats gave 5.0-5.7.
- **The mA scale is doubtful.** An inline meter peaked at 1.41 A while the registers summed to 343 raw = 2.23 A, so the
  register read about 1.6x high. One data point, and the peaks may not line up in time. Nobody has calibrated this
  properly: **we could be first.**

Why **[ours]**: the 1:345 gearbox has enough friction to hold small loads by itself, so the motor only shows what is left.

### What works in practice

Nori Bot v1 ([2605.16537v1](https://arxiv.org/abs/2605.16537v1)) runs this on STS3215s. **[said]** unless noted:

- **Grip force:** `clip((|I| - 20) / (90 - 20), 0, 1)` in raw units, calibrated per gripper. It needs a **soft TPU finger**:
  current then ramps with the squeeze. A rigid finger only gives a step. Their force trace figure is modelled, not measured.
- **Stall detector:** 15 samples at 50 Hz with high current and almost no movement. The gripper drops to torque limit 200; other
  joints retry once, then drop to 100. It restores when the goal changes.
- Four weeks of logs: 23 gripper stalls, 6 joint stalls, 1 firmware trip, no burnt servos (two had burnt before). **[data]**
- Record current as an observation; keep actions as positions.

**Use "current rises and the joint isn't moving", never a current threshold alone [ours].** Our failed elbow drew only 78-156 mA
while stuck. Our healthy left elbow peaks at 936-960 mA in normal motion. A threshold would have flagged the wrong one.

### Proposed experiment (robot laptop, not run yet)

`power_log.py` and `remote/telemetry.py` already read current, and telemetry also reads load. Stop `xlerobot-remote-host`
first, and keep hands clear.

1. **Friction band.** Left `shoulder_lift` or `elbow_flex`, weights 0/100/200/300/500 g at a measured distance. Approach the same
   angle from below, then from above. Hold 60 s each. Log current, load, position error, temperature and voltage. The
   gap between the two approaches is the error bar on any torque estimate.
2. **Scale.** Inline ammeter in one arm's 12 V lead, steady loads instead of peaks, 5+ points. This settles the 1.6x question.
3. **Grip.** Close on a kitchen scale in small steps, rigid finger, then TPU finger. Plot grams against current and load.
4. **Stall detector, log-only,** during normal teleop. Count false alarms before letting it change any torque limit.

Stop at 55 C, stay at or below 500 g, and never raise `Torque_Limit` or `Overload_Torque`. Their joint slipped at 1 kg and hit 65 C after
20 min at 900 g.

## 3. Raising and lowering the arms

XLeRobot's maintainers explored a lift and dropped it: maintenance and stability were hard with servo motors only, and
more degrees of freedom make data collection harder and hurt policies (`assemble_2wheel.md`). **[said]** Others have built one:

| Design | Drive | Travel | Speed | Status |
|---|---|---|---|---|
| [PROcrush/xlerobot-lift-control](https://github.com/PROcrush/xlerobot-lift-control) | 2x STS3215, T10 lead screw, 20 mm/turn | 340 mm | ~15 mm/s, ~23 s **[ours]** | Code + 3 STLs. **Same bus layout as ours** |
| Nori Bot v1 | 1x STS3215, RM1605 ball screw, 5 mm/turn, 2 rails, 4 blocks | 600 mm | ~4 mm/s, ~160 s **[ours]** | $287 in parts. Files promised, no repo found |
| Nori A3 (v2 paper) | 3-stage steel standing-desk column | 760 mm | 30 mm/s | Replaced the v1 screw. Not open hardware |
| [AhaRobot](https://github.com/hilookas/Astra_Hardwares) | Stepper + belt slides, optical home switch | 1250 mm | not noted | CAD open, non-commercial licence |
| [Grievous](https://www.alexkoven.com/project/grievous/) | No lift: two extra low arms on the cart | - | - | Alternative approach |

Speeds marked **[ours]** assume 45 rpm no-load; real ones will be lower.

### PROcrush lift: the best starting point

It targets the 0.4 two-wheel base, with lift servos on **IDs 11 and 12** of the right-arm + wheel bus, where 1-6, 9 and 10 are taken, as
on ours. The README says it was tested on hardware. Setup writes `Operating_Mode = 3` (multi-turn step), position limits 0/0 and
`Angular_Resolution = 4`, giving 51.2 steps/mm. It homes upwards by stall current (80 raw, about 520 mA) and then backs off 200 steps.
Avoid one-piece slit couplers (they stretch and twist); use clamped jaw couplers. **[said]**

Hardware, from the parts list of [HomeBot](https://github.com/choco-robot/HomeBot) (`homebot-plus` branch), the single-arm robot this
design comes from **[said]**. The two STS3215 12 V servos are the only motors:

| Part | Qty |
|---|---|
| T10 lead screw, 10 mm x 50 cm, 20 mm/turn, with brass nut | 2 |
| Smooth rod, 10 mm x 50 cm, + SK10 supports | 2 + 2 |
| SCS10UU linear bearing | 2 |
| KP000 bearing block | 2 |
| Coupler, 6 to 10 mm (HomeBot lists the elastic type; PROcrush warns against slit ones) | 2 |
| Printed servo mounts / bearing brackets | 2 / 4 |

Each servo turns its own screw, so a stall on one side can tilt and jam the platform. No load measurements are published, and two arms
on two 10 mm rods looks light. **[ours]**

Problems we found reading the code **[code]**:

- **Height is assumed, not measured.** After each command it stores the target as the current height, and the position
  readback is commented out. After a stall or lost packet the height is wrong until the next homing.
- **Homing cuts torque at the top** to stop the motors. A 20 mm lead on a 10 mm screw has a thread angle of about 37°, against
  about 6-11° of friction, so **the screw won't hold by itself**. Only gearbox drag stops the arms dropping. **[ours]**
- Both servos get the same steps, but nothing checks that they stay in step.
- The docs give the homing threshold as 300 mA; the code uses 80 raw units and prints them as "mA".

### If we build one

1. **Don't add it to bus2 as it stands.** That bus carries the right arm and the wheels, and only recently became reliable. Use a third
   USB board with its own fused 12 V feed. **[ours]**
2. **Make it safe with the power off:** a counterweight, gas/constant-force spring or brake, plus end stops. Pulling 12 V is our only
   real e-stop, and it must not drop both arms. **[ours]**
3. **Use a real home switch** (AhaRobot does). Keep stall current as the backup.
4. **Stiffness matters more than force.** Nori's single-rod prototype twisted and broke policies trained at another height; two
   rails with four blocks fixed it. Carry both arms on one crossbar so their relative position never changes. **[said]**
5. **Move the lift only when the base and arms are still**, and record its height as an observation.
6. **Try fixed heights first:** bolt the arm plate at two or three heights and see which tasks need them. **[ours]**

For a full build, consider a second-hand standing-desk column: that is what Nori moved to after the servo screw. **[ours]**

## 4. Power and wiring

| Symptom | Cause and fix | Source |
|---|---|---|
| Shared bus falls 12.2 -> 0.3 V when the arms move; needs a power cycle | USB-C ports limited to 3 A/5 A. Arms moved to the 12 V 10 A car socket: 12.0 V ±0.1 in five 1-min trials | *Cutting the Cord* [2603.09051](https://arxiv.org/abs/2603.09051) **[data]** |
| Bus reads about 4.9 V, arms sag, then output drops to 20 % | 12 V is off or tripped and only USB power is left | Pounce **[said]** |
| Raspberry Pi 5 undervoltage when servos move, on separate ports | Ground loop through USB suggested, USB isolator proposed. Unconfirmed | XLeRobot #140 **[said]** |
| `no status packet` during reset-to-start | Power or wiring; retries cover rare cases | #119 **[said]** |
| Results change while the power bank charges | Current read 8 % lower. Note the charging state in every test | Minko82 **[data]** |
| Head motor ID 7 burnt | Long cable involved | #85 **[said]** |

*Cutting the Cord* limits: arms torque 450, acceleration 40; wheels and neck 650 and 20. Its fuse table and text disagree on the arm
supply rating, so don't copy its fuse sizes.

## 5. Servos

- **Overload latch:** above the overload threshold for 2 s, output falls to 20 % until a new `Goal_Position` is written. It looks like
  a power loss. (Minko82) **[data]**
- **Never set the goal to where a sagging arm settled.** The arm drops further each time. (Minko82) **[data]**
- **Lower arms gently:** ramp `Torque_Limit` 450 -> 0 over 8 s in 24 steps instead of cutting torque. (Minko82) **[code]**
- **A gripper goal past the hard stop** holds the servo at full stall current until it trips. Leave a few ticks. (Pounce) **[said]**
- **Protection values differ widely.** lerobot grippers: 500/250/25 (max torque/protection current/overload torque). Pinc:
  800/250/80. Nori: max torque 600, current 450. Nori's 450 is *looser* than our arm value of 310; don't copy it. **[code] [said]**
- **`shoulder_lift` calibrated as 0-4095** means the encoder wrapped. Recalibrate. (Minko82) **[data]**
- **Clamp goals to the calibrated range.** lerobot 0.4.1 doesn't in `DEGREES` mode. We use the ±100 mode, which clamps, unless
  `use_degrees=True`. (Nori) **[code]**
- **Firmware 3.10 overload error:** fixed by updating lerobot (#70). Set head IDs one at a time at 1 Mbps (#38). **[said]**

## 6. Base and mechanics

- **Speed register trap:** a wheel switched from position to velocity mode treats the old `Goal_Velocity` as a command and takes off.
  Write 0 in the same step. (Pounce) **[code]**
- **One owner per wheel group.** Two input sources sharing a "last value sent" cache left the wheels rolling after release. Never mark a
  stop as sent until the write succeeded. (Pounce) **[code]**
- **0.4.0 dual-wheel CAD:** hub is 30.40 mm, bearing bore 30 mm; the servo mount is tight too (#174). The cart must be the
  **large** RÅSKOG (#105). **[said]**
- **Single-screw wheel hubs work loose** (#25, #45). MakerMods used bearing-supported wheels and square-nut traps. **[said]**
- **4 walls, 15 % infill** raised part yield force from 11.1 to 18.5 N (*Cutting the Cord*). **[data]**

## 7. Joy-Con, teleop and remote

- **Upstream has no Joy-Con recording script** (#86, #117). [guagua-cpu/Xlerobot_Joycon](https://github.com/guagua-cpu/Xlerobot_Joycon)
  has one with a dataset shell script. File list seen, not reviewed.
- **Gripper trigger:** a proportional trigger always went to full close. "Move while held, stop on release" worked better.
  (Pounce, user-tested) **[said]**
- **Hands-free base:** foot pedals plus a phone for head tracking beat the keyboard in a 30-person study: on the
  garbage-bin task, 67 s against 80 s and 89.6 % success against 75.3 % (their table; the text says 86.6 %) ([2603.07672](https://arxiv.org/abs/2603.07672)). An option if thumbsticks get crowded. **[data]**
- **Three video streams are unstable** over LiveKit; they recommend two (portal-xlerobot). Worth knowing for MediaMTX. **[said]**
- **USB cameras:** use MJPG, separate controllers and `/dev/v4l/by-path` names (#88, Vesalius). **[said]**
- **`pynput` needs X11**; it fails over SSH and Wayland (#52). **[said]**
- **Background threads must not call the GUI, and the GUI must not wait on the bus thread.** Closing a port deadlocked. (Pounce) **[code]**

## 8. Recording and training

- **Record in small batches** (5 episodes, `--resume`). The parquet footer is only written at the end, so a power cut loses the whole
  run. (Minko82) **[data]**
- **Check action keys.** `left_shoulder_pan.pos` against `left_arm_shoulder_pan.pos` recorded every arm action as 0.0 without an error.
  (Vesalius) **[said]**
- **Check gripper direction.** Vesalius' build inverts gripper actions but not observations. Our payload has no such inversion. **[code]**
- **`n_action_steps` must outlast pauses in the demos.** 10 froze 20 of 20 runs; 50-100 worked. (Minko82) **[data]**
- **SmolVLA learned the slot, not the object.** With two tools swapped it picked the right one 0 of 60 times; remapping the instruction gave 33 of
  40. (Vesalius) **[data]**
- **Fine-tune SmolVLA with `--policy.path=lerobot/smolvla_base`.** `--policy.type=smolvla` leaves a random, frozen vision model.
  (Vesalius) **[said]**
- **Match the start pose.** A wrist roll off the training pose failed almost every pick. (Vesalius) **[said]**
- **Towel folding:** GR00T N1.7 with 546 demos took success from 10 % (rules) to 64 %. (laundry-bot) **[data]**
- **MolmoAct2 on SO-101** wants degrees, two cameras and short prompts such as "Grasp X, lift, place in Y". Cutlery isn't in its training
  data. (xle-hack) **[data]**

## 9. Not known

- True mA per raw unit on the STS3215, and how much it varies between servos.
- Real speed and payload of any servo-driven lift. Nobody published measurements.
- Whether PROcrush's screw drops when power is cut.
- Cause of the Pi 5 undervoltage in #140.
- Cause of Vesalius' intermittent "hovering" policy. They ruled out seven causes, including the model file, prompt, motor tracking and cameras.

## 10. Sources and how far each was read

- **Read closely:** XLeRobot issues and PRs (long comments cut at 900 characters), Minko82/xlerobot-pro-data, Nori v1 and v2,
  *Cutting the Cord*, PROcrush/xlerobot-lift-control, MakerMods, Grievous.
- **Read in part, searched for problems:** Pounce, Vesalius-Ai, RoboCrew, pinc, portal-xlerobot, xle-hack, xlerobot-webxr,
  home_service_demo, laundry-bot, OneRobotAI, AhaRobot (paper and file list).
- **README only:** brainbot, XLVR, XLeRobot-ROS2, xlerobot-mcp, Maque, Perception Engine, xlerobot_gazebo, mecanum-control, X1,
  XLeRobot-dev, haixuanTao/xlerobot, kinesthetic-recorder, HRI teleop, QWEN-XLeRobot, isaaclab, sim2real_isaacsim, dexbotic.
- **Abstract or skim:** 2603.07672, 2511.16200, 2603.12730, 2604.22363, 2607.04171, ElasticFlow, MARS-RA. Mostly policy and simulation
  research, with little on hardware.
- **Little there:** AlohaRobot/xlerobot_ros (no README), caizonglin/xlerobot_joycon (a lerobot fork; its Joy-Con changes were not
  examined).
- **Couldn't read:** the Hackster page for Matcha Bot (blocks automated access), the MuJoCo page (came back empty).
