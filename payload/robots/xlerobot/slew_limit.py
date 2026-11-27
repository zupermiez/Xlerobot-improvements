"""Goal-position slew limiter for XLeRobot arms/head (3-omniwheel and 2-wheel variants).

Why: every teleop script starts by sending both arms to the zero pose in one jump.
From a folded pose that's 12 servos accelerating at once, and the inrush (>1.4 A
on one bus within 90 ms in power.csv) trips the over-current protection of a USB-C
PD power bank -- one bus goes silent, the other sags to ~5 V, the script crashes.

What it does: instead of writing the requested Goal_Position directly, the robot
moves its commanded goal toward the request at a bounded rate (in the same units
as the `.pos` values: -100..100 for joints, 0..100 for the gripper, or degrees if
use_degrees=True).

  * Startup (right after connect): slow rate, and the groups move one after the
    other -- left arm + head first, right arm only once the left has arrived.
  * After that: a faster rate that normal teleop steps stay under, but that still
    turns a "reset to zero" key or a policy jump into a ramp instead of a step.

Env overrides (0 disables that stage):
  XLEROBOT_STARTUP_SPEED  default 30  units/s during the staged startup
  XLEROBOT_ARM_MAX_SPEED  default 90  units/s afterwards
  XLEROBOT_STARTUP_ORDER  left (default: left arm + head, then right arm)
                          right (right arm, then left arm + head)
                          together (everything ramps at once, still slow)
"""

import logging
import os
import time

logger = logging.getLogger(__name__)

SETTLE_TOL = 1.0  # a group counts as arrived when every joint's goal is within this of the request
MAX_DT = 0.1  # a stalled loop must not earn a big jump on its next call
STAGE_TIMEOUT_S = 8.0  # never hold the next group longer than this, even if one joint won't settle


def _env_speed(name: str, default: float) -> float | None:
    raw = os.environ.get(name)
    try:
        value = float(raw) if raw not in (None, "") else default
    except ValueError:
        logger.warning(f"{name}={raw!r} is not a number, using {default}")
        value = default
    return value if value > 0 else None


class GoalSlewLimiter:
    def __init__(
        self,
        groups: list[list[str]],
        startup_speed: float | None,
        max_speed: float | None,
        labels: list[str] | None = None,
    ):
        """groups: action keys (e.g. 'left_arm_elbow_flex.pos'), in the order they ramp at startup.
        labels: a name per group for the log ("left arm + head", ...)."""
        labels = labels or [f"group {i + 1}" for i in range(len(groups))]
        kept = [(list(g), lab) for g, lab in zip(groups, labels, strict=False) if g]
        self.groups = [g for g, _ in kept]
        self.labels = [lab for _, lab in kept]
        self.startup_speed = startup_speed
        self.max_speed = max_speed
        self.goal: dict[str, float] = {}
        self.last_t: float | None = None
        self.stage = 0 if startup_speed else len(self.groups)  # index of the group ramping now
        self.stage_t0: float | None = None

    @classmethod
    def from_env(cls, left: list[str], right: list[str]) -> "GoalSlewLimiter":
        """left: left arm + head action keys, right: right arm action keys."""
        order = os.environ.get("XLEROBOT_STARTUP_ORDER", "left").strip().lower()
        orders = {"left": [left, right], "right": [right, left], "together": [left + right]}
        names = {"left": ["left arm + head", "right arm"], "right": ["right arm", "left arm + head"],
                 "together": ["both arms + head"]}
        if order not in orders:
            logger.warning(f"XLEROBOT_STARTUP_ORDER={order!r} unknown (left/right/together), using 'left'")
            order = "left"
        logger.warning(f"Soft start order: {order}")
        return cls(
            orders[order],
            startup_speed=_env_speed("XLEROBOT_STARTUP_SPEED", 30.0),
            max_speed=_env_speed("XLEROBOT_ARM_MAX_SPEED", 90.0),
            labels=names[order],
        )

    @property
    def in_startup(self) -> bool:
        return self.stage < len(self.groups)

    def seed(self, positions: dict[str, float]) -> None:
        """Start from where the joints actually are (call right after torque-on)."""
        self.goal.update(positions)
        self.last_t = time.perf_counter()
        if self.in_startup:
            logger.warning(
                f"Soft start: arms ramp to their first target at {self.startup_speed:g} units/s, "
                f"one group at a time (XLEROBOT_STARTUP_SPEED=0 to skip)"
            )

    def limit(self, requested: dict[str, float]) -> dict[str, float]:
        """Return the goals to actually write. Keys never seeded pass through unchanged."""
        now = time.perf_counter()
        dt = MAX_DT if self.last_t is None else min(now - self.last_t, MAX_DT)
        self.last_t = now

        if self.in_startup:
            speed = self.startup_speed
            held = set().union(*self.groups[self.stage + 1:])
        else:
            speed, held = self.max_speed, set()

        out = {}
        for key, want in requested.items():
            have = self.goal.get(key)
            if have is None or speed is None:
                out[key] = want
            elif key in held:
                out[key] = have  # later startup group: keep holding where it is
            else:
                step = speed * dt
                out[key] = have + max(-step, min(step, want - have))
            if have is not None:
                self.goal[key] = out[key]

        if self.in_startup:
            if self.stage_t0 is None:
                self.stage_t0 = now
                self._log_stage_start()
            group = self.groups[self.stage]
            # Judged only on calls that command this group: scripts often send one arm per
            # call (left, then right), and a right-only call must not count as "left arrived".
            # A group nobody commands at all is released by STAGE_TIMEOUT_S.
            present = [k for k in group if k in requested]
            arrived = bool(present) and all(abs(requested[k] - out[k]) <= SETTLE_TOL for k in present)
            if arrived or now - self.stage_t0 > STAGE_TIMEOUT_S:
                self._next_stage(now)
        return out

    def _next_stage(self, now: float) -> None:
        self.stage += 1
        self.stage_t0 = now
        if self.in_startup:
            self._log_stage_start()
        else:
            logger.warning("Soft start done -- arms at full teleop speed.")

    def _log_stage_start(self) -> None:
        # Logged so a crash can be placed: "died right after 'right arm' started" vs mid-ramp.
        logger.warning(f"Soft start: {self.labels[self.stage]} now moving "
                       f"(stage {self.stage + 1}/{len(self.groups)})")
