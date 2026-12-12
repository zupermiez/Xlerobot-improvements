"""Joy-Con intent -> XLeRobot 2-wheel action, run on the robot by the remote host.

The arm mapping is the same math as examples/7_xlerobot_2wheels_teleop_joycon.py
(`SimpleTeleopArm.handle_joycon_input`, kp=1 so P-control is just "goal = target"). The head
and base differ in one way: the local script steps them once per loop iteration, so its speed
depends on how fast the loop runs. Here they are rate-based (deg/s, speed/s) and scaled by the
real loop dt, so behaviour doesn't change with network or bus timing.

Button names are those joyconrobotics' ButtonEventJoyCon uses: right: a b x y r zr plus home
r-stick, left: up down left right l zl minus capture l-stick.
"""

from __future__ import annotations

from lerobot.model.SO101Robot import SO101Kinematics

ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
ZERO_POSE = dict.fromkeys(ARM_JOINTS, 0.0)
# The "Park" rest pose is not guessed here: it's captured on the robot from the dashboard
# ("Save pose as park") and stored by the supervisor.

HEAD_SPEED = 60.0  # units/s while a D-pad button is held
BASE_ACCEL = 10.0  # speed multiplier/s (same slope as the local smooth controller)
BASE_DECEL = 10.0
BASE_MAX_MULT = 5.0
MIN_VEL = 0.02


class ArmMapper:
    """Joy-Con pose -> arm joint targets (copy of SimpleTeleopArm.handle_joycon_input)."""

    def __init__(self, prefix: str):
        self.prefix = prefix
        self.kin = SO101Kinematics()
        self.target = dict(ZERO_POSE)
        self.ik_failures = 0

    def update(self, pose, grip: float) -> dict[str, float]:
        x, y, z, roll_, pitch_, _yaw = pose
        pitch = -pitch_ * 60 + 10
        cur_x = 0.1629 + x
        cur_y = 0.1131 + z
        self.target["shoulder_pan"] = y * 250.0
        try:
            j2, j3 = self.kin.inverse_kinematics(cur_x, cur_y)
            self.target["shoulder_lift"] = j2
            self.target["elbow_flex"] = j3
        except Exception:
            self.ik_failures += 1  # keep the last reachable solution
        self.target["wrist_flex"] = -self.target["shoulder_lift"] - self.target["elbow_flex"] + pitch
        self.target["wrist_roll"] = roll_ * 45
        self.target["gripper"] = grip
        return self.action()

    def set_pose(self, pose: dict[str, float]) -> dict[str, float]:
        self.target = dict(pose)
        return self.action()

    def action(self) -> dict[str, float]:
        return {f"{self.prefix}_arm_{j}.pos": v for j, v in self.target.items()}


class HeadMapper:
    """Left D-pad -> head pan/tilt targets (up/down: head_motor_2, left/right: head_motor_1)."""

    def __init__(self, start: dict[str, float] | None = None):
        start = start or {}
        self.target = {"head_motor_1": start.get("head_motor_1.pos", 0.0),
                       "head_motor_2": start.get("head_motor_2.pos", 0.0)}

    def update(self, buttons: frozenset[str], dt: float) -> dict[str, float]:
        step = HEAD_SPEED * dt
        if "up" in buttons:
            self.target["head_motor_2"] += step
        if "down" in buttons:
            self.target["head_motor_2"] -= step
        if "left" in buttons:
            self.target["head_motor_1"] += step
        if "right" in buttons:
            self.target["head_motor_1"] -= step
        for k in self.target:
            self.target[k] = max(-100.0, min(100.0, self.target[k]))
        return self.action()

    def set_pose(self, pose: dict[str, float]) -> dict[str, float]:
        self.target = dict(pose)
        return self.action()

    def action(self) -> dict[str, float]:
        return {f"{k}.pos": v for k, v in self.target.items()}


class BaseMapper:
    """Right X/B/Y/A -> differential-drive velocity with linear accel/decel
    (SmoothBaseController from the local script; Y forward, A backward, X left, B right)."""

    def __init__(self, speed_levels: list[dict[str, float]]):
        self.levels = speed_levels
        self.mult = 0.0
        self.last_dir = {"x.vel": 0.0, "theta.vel": 0.0}

    def stop(self) -> dict[str, float]:
        self.mult = 0.0
        self.last_dir = {"x.vel": 0.0, "theta.vel": 0.0}
        return {"x.vel": 0.0, "theta.vel": 0.0}

    def update(self, buttons: frozenset[str], speed_index: int, dt: float) -> dict[str, float]:
        lvl = self.levels[max(0, min(speed_index, len(self.levels) - 1))]
        d = {"x.vel": 0.0, "theta.vel": 0.0}
        if "y" in buttons:
            d["x.vel"] += lvl["linear"]
        if "a" in buttons:
            d["x.vel"] -= lvl["linear"]
        if "x" in buttons:
            d["theta.vel"] += lvl["angular"]
        if "b" in buttons:
            d["theta.vel"] -= lvl["angular"]
        if any(d.values()):
            self.last_dir = d
            self.mult = min(self.mult + BASE_ACCEL * dt, BASE_MAX_MULT)
        else:
            self.mult = max(self.mult - BASE_DECEL * dt, 0.0)
            d = dict(self.last_dir) if self.mult > 0.01 else {"x.vel": 0.0, "theta.vel": 0.0}
        out = {}
        for k, v in d.items():
            val = v * self.mult
            if self.mult > 0.01 and v and abs(val) < MIN_VEL:
                val = MIN_VEL if v > 0 else -MIN_VEL
            out[k] = val
        return out
