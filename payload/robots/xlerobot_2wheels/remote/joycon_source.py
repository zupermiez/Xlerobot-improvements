"""Joy-Con reading for the remote client, with drop detection and background re-attach.

`FixedAxesJoyconRobotics` is the class from examples/7_xlerobot_2wheels_teleop_joycon.py
(same stick centres, gripper toggle and button handling), copied so the client doesn't import
an example script. `Hand` wraps one Joy-Con: a hook on every input report (~60 Hz) gives a
liveness timestamp. When reports stop for `STALE_S` (Bluetooth drop, battery), the hand reports
not-ok and a background thread re-attaches as soon as the controller is back. The session
keeps running meanwhile.
"""

from __future__ import annotations

import logging
import math
import threading
import time

from .protocol import HandIntent

logger = logging.getLogger(__name__)

STALE_S = 0.5
LEVEL_PITCH = 10 / 60  # rad; ArmMapper turns this pitch into a level wrist (its "+ 10" offset)
REZERO_S = 1.0  # after a recalibration keep re-levelling this long, until the tilt filter has settled
RIGHT_BUTTONS = ("x", "b", "y", "a", "home", "plus")
LEFT_BUTTONS = ("up", "down", "left", "right", "capture", "minus")


def _fixed_axes_class():
    from joyconrobotics import JoyconRobotics

    class FixedAxesJoyconRobotics(JoyconRobotics):
        home_presses = 0  # PLUS presses so far. button_control can't tell: see common_update
        tilt_zero = None  # (roll, pitch) that counts as a level wrist; None = gravity decides
        rezero_until = 0.0

        def __init__(self, device, **kwargs):
            super().__init__(device, **kwargs)
            if self.joycon.is_right():
                self.joycon_stick_v_0 = 1900
                self.joycon_stick_h_0 = 2100
            else:
                self.joycon_stick_v_0 = 2300
                self.joycon_stick_h_0 = 2000
            self.gripper_speed = 0.4
            self.gripper_direction = 1
            self.gripper_min = 0
            self.gripper_max = 90
            self.last_gripper_button_state = 0

        def common_update(self):
            speed_scale = 0.001
            roll, pitch, yaw = self.get_orientation()
            jc = self.joycon
            right = jc.is_right()
            home = (jc.get_button_home() if right else jc.get_button_capture()) == 1
            if home or time.monotonic() < self.rezero_until:
                self.tilt_zero = (roll, pitch)  # however it's held now = wrist level
            if self.tilt_zero is not None:
                pitch -= self.tilt_zero[1]  # the stick moves the hand the way the gripper points
            v = jc.get_stick_right_vertical() if right else jc.get_stick_left_vertical()
            if v > 300 + self.joycon_stick_v_0 or v < self.joycon_stick_v_0 - 300:
                d = speed_scale * (v - self.joycon_stick_v_0) / 1000
                self.position[0] += d * self.dof_speed[0] * self.direction_reverse[0] * math.cos(pitch)
                self.position[2] += d * self.dof_speed[1] * self.direction_reverse[1] * math.sin(pitch)
            h = jc.get_stick_right_horizontal() if right else jc.get_stick_left_horizontal()
            if h > 300 + self.joycon_stick_h_0 or h < self.joycon_stick_h_0 - 300:
                self.position[1] += (speed_scale * (h - self.joycon_stick_h_0) / 1000
                                     * self.dof_speed[1] * self.direction_reverse[1])
            if (jc.get_button_r() if right else jc.get_button_l()) == 1:
                self.position[2] += speed_scale * self.dof_speed[2] * self.direction_reverse[2]
            if (jc.get_button_r_stick() if right else jc.get_button_l_stick()) == 1:
                self.position[2] -= speed_scale * self.dof_speed[2] * self.direction_reverse[2]
            if home:
                self.position = self.offset_position_m.copy()
            for event_type, status in self.button.events():
                if (right and event_type == "plus" and status == 1) or (not right and event_type == "minus" and status == 1):
                    self.reset_button = 1
                    # reset_joycon() blocks 2 s. A PLUS released meanwhile is the next event in this loop and
                    # clears reset_button, so the press was never reported (2026-12-30). Count it first.
                    self.home_presses += 1
                    self.reset_joycon()
                    self.rezero_until = time.monotonic() + REZERO_S
                elif right and event_type == "a":
                    self.next_episode_button = status
                elif right and event_type == "y":
                    self.restart_episode_button = status
                else:
                    self.reset_button = 0
            if right:
                pressed = (jc.get_button_zr() if not self.change_down_to_gripper else jc.get_button_stick_r_btn()) == 1
            else:
                pressed = (jc.get_button_zl() if not self.change_down_to_gripper else jc.get_button_stick_l_btn()) == 1
            if pressed and self.last_gripper_button_state == 0:
                self.gripper_direction *= -1
            self.last_gripper_button_state = pressed
            if pressed:
                new = self.gripper_state + self.gripper_direction * self.gripper_speed
                if self.gripper_min <= new <= self.gripper_max:
                    self.gripper_state = new
            if right:
                if self.next_episode_button == 1:
                    self.button_control = 1
                elif self.restart_episode_button == 1:
                    self.button_control = -1
                elif self.reset_button == 1:
                    self.button_control = 8
                else:
                    self.button_control = 0
            return self.position, self.gripper_state, self.button_control

        def levelled(self, pose):
            """The pose with roll / pitch relative to the last HOME / CAPTURE or recalibration."""
            if self.tilt_zero is None:
                return pose
            x, y, z, roll, pitch, yaw = pose
            return [x, y, z, roll - self.tilt_zero[0], pitch - self.tilt_zero[1] + LEVEL_PITCH, yaw]

    return FixedAxesJoyconRobotics


class Hand:
    def __init__(self, side: str):
        self.side = side
        self.jc = None
        self.last_report = 0.0
        self.attaching = False
        self.attach_error = ""
        self.attaches = 0
        self._lock = threading.Lock()
        self.ensure()

    @property
    def ok(self) -> bool:
        return self.jc is not None and time.monotonic() - self.last_report < STALE_S

    def ensure(self) -> None:
        """Start a background attach if this hand isn't live and none is running."""
        with self._lock:
            if self.ok or self.attaching:
                return
            self.attaching = True
        threading.Thread(target=self._attach, name=f"joycon-{self.side}", daemon=True).start()

    def _attach(self) -> None:
        try:
            from joyconrobotics.device import get_L_id, get_R_id

            if (get_R_id() if self.side == "right" else get_L_id())[0] is None:
                self.attach_error = "not connected over Bluetooth"
                time.sleep(1.0)
                return
            old, self.jc = self.jc, None
            if old is not None:
                try:
                    old.running = False
                    old.disconnect()
                except Exception:
                    pass
            jc = _fixed_axes_class()(self.side, dof_speed=[2, 2, 2, 1, 1, 1])

            def hook(_joycon):
                self.last_report = time.monotonic()

            jc.joycon._input_hooks.append(hook)
            self.last_report = time.monotonic()
            self.jc = jc
            self.attaches += 1
            self.attach_error = ""
            logger.warning(f"[joycon] {self.side} attached")
        except Exception as e:
            self.attach_error = str(e)[:120]
            time.sleep(1.0)
        finally:
            self.attaching = False

    def read(self) -> tuple[HandIntent, int]:
        """(intent for this hand, number of PLUS / MINUS presses since it attached)."""
        if not self.ok:
            self.ensure()
            return HandIntent(), 0
        try:
            pose, grip, _ = self.jc.get_control()
            pose = self.jc.levelled(pose)
            j = self.jc.joycon
            names = RIGHT_BUTTONS if self.side == "right" else LEFT_BUTTONS
            btn = frozenset(n for n in names if getattr(j, f"get_button_{n}")() == 1)
            return HandIntent(True, tuple(float(v) for v in pose), float(grip), btn), self.jc.home_presses
        except Exception as e:
            logger.warning(f"[joycon] {self.side} read failed: {e}")
            self.jc = None
            return HandIntent(), 0


class FakeHand:
    """Deterministic stand-in (client --fake-joycons): slow sine on x, buttons from a set."""

    def __init__(self, side: str):
        self.side = side
        self.ok = True
        self.attach_error = ""
        self.buttons: set[str] = set()
        self.t0 = time.monotonic()

    def read(self) -> tuple[HandIntent, int]:
        t = time.monotonic() - self.t0
        pose = (0.02 * math.sin(t * 0.5), 0.0, 0.0, 0.0, 0.0, 0.0)
        return HandIntent(True, pose, 10.0, frozenset(self.buttons)), 0
