#!/usr/bin/env python

# Copyright 2024 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import logging
import re
import time
from functools import cached_property
from itertools import chain
from typing import Any

import numpy as np

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.feetech import (
    FeetechMotorsBus,
    OperatingMode,
)

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from ..xlerobot.debug_logs import start_session
from ..xlerobot.power_log import PowerLogger
from ..xlerobot.slew_limit import GoalSlewLimiter
from .config_xlerobot_2wheels import XLerobot2WheelsConfig

logger = logging.getLogger(__name__)


class XLerobot2Wheels(Robot):
    """
    The robot includes a two-wheel differential drive mobile base and a remote follower arm.
    The leader arm is connected locally (on the laptop) and its joint positions are recorded and then
    forwarded to the remote follower arm (after applying a safety clamp).
    In parallel, keyboard teleoperation is used to generate raw velocity commands for the wheels.
    """
    # Motor ids only one bus carries, used to tell the USB boards apart at connect.
    _BUS1_ONLY_IDS: tuple[int, ...] = (7, 8)  # bus1: left arm + head
    _BUS2_ONLY_IDS: tuple[int, ...] = (9, 10)  # bus2: right arm + base

    config_class = XLerobot2WheelsConfig
    name = "xlerobot_2wheels"

    def __init__(self, config: XLerobot2WheelsConfig):
        super().__init__(config)
        self.config = config
        self.teleop_keys = config.teleop_keys
        # Define three speed levels and a current index
        self.speed_levels = [
            {"linear": 0.1, "angular": 30},  # slow
            {"linear": 0.2, "angular": 60},  # medium
            {"linear": 0.3, "angular": 90},  # fast
        ]
        self.speed_index = 0  # Start at slow
        # Last known-good head positions, used as a fallback when the head motors
        # (ids 7/8, sharing bus1 with the left arm) drop a sync_read/sync_write so a
        # flaky connection doesn't crash the whole teleop loop over a non-critical joint.
        self._last_head_pos: dict[str, float] = {}
        norm_mode_body = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        if self.calibration.get("left_arm_shoulder_pan") is not None:
            calibration1 = {
                "left_arm_shoulder_pan": self.calibration.get("left_arm_shoulder_pan"),
                "left_arm_shoulder_lift": self.calibration.get("left_arm_shoulder_lift"),
                "left_arm_elbow_flex": self.calibration.get("left_arm_elbow_flex"), 
                "left_arm_wrist_flex": self.calibration.get("left_arm_wrist_flex"),
                "left_arm_wrist_roll": self.calibration.get("left_arm_wrist_roll"),
                "left_arm_gripper": self.calibration.get("left_arm_gripper"),
                "head_motor_1": self.calibration.get("head_motor_1"),
                "head_motor_2": self.calibration.get("head_motor_2"),
            }
        else:
            calibration1 = self.calibration
        
        self.bus1 = FeetechMotorsBus(
            port=self.config.port1,
            motors={
                # left arm
                "left_arm_shoulder_pan": Motor(1, "sts3215", norm_mode_body),
                "left_arm_shoulder_lift": Motor(2, "sts3215", norm_mode_body),
                "left_arm_elbow_flex": Motor(3, "sts3215", norm_mode_body),
                "left_arm_wrist_flex": Motor(4, "sts3215", norm_mode_body),
                "left_arm_wrist_roll": Motor(5, "sts3215", norm_mode_body),
                "left_arm_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
                # head
                "head_motor_1": Motor(7, "sts3215", norm_mode_body),
                "head_motor_2": Motor(8, "sts3215", norm_mode_body),
            },
            calibration= calibration1,
        )
        if self.calibration.get("right_arm_shoulder_pan") is not None:
            calibration2 = {
                "right_arm_shoulder_pan": self.calibration.get("right_arm_shoulder_pan"),
                "right_arm_shoulder_lift": self.calibration.get("right_arm_shoulder_lift"),
                "right_arm_elbow_flex": self.calibration.get("right_arm_elbow_flex"),
                "right_arm_wrist_flex": self.calibration.get("right_arm_wrist_flex"),
                "right_arm_wrist_roll": self.calibration.get("right_arm_wrist_roll"),
                "right_arm_gripper": self.calibration.get("right_arm_gripper"),
                "base_left_wheel": self.calibration.get("base_left_wheel"),
                "base_right_wheel": self.calibration.get("base_right_wheel"),
            }
        else:
            calibration2 = self.calibration
        self.bus2= FeetechMotorsBus(
            port=self.config.port2,
            motors={
                # right arm
                "right_arm_shoulder_pan": Motor(1, "sts3215", norm_mode_body),
                "right_arm_shoulder_lift": Motor(2, "sts3215", norm_mode_body),
                "right_arm_elbow_flex": Motor(3, "sts3215", norm_mode_body),
                "right_arm_wrist_flex": Motor(4, "sts3215", norm_mode_body),
                "right_arm_wrist_roll": Motor(5, "sts3215", norm_mode_body),
                "right_arm_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
                # base - only 2 wheels for differential drive
                "base_left_wheel": Motor(9, "sts3215", MotorNormMode.RANGE_M100_100),
                "base_right_wheel": Motor(10, "sts3215", MotorNormMode.RANGE_M100_100),
            },
            calibration=calibration2,
        )
        if config.disable_head:
            self._drop_motors(self.bus1, ["head_motor_1", "head_motor_2"])
        if config.disable_base:
            self._drop_motors(self.bus2, ["base_left_wheel", "base_right_wheel"])
        # disable_right_arm: the right arm's servos are never touched. Its joints become virtual --
        # observations echo the last commanded goal -- so teleop scripts written for two arms run
        # unchanged. Don't record datasets this way (the right arm data would be fake).
        self._right_arm_names = [m for m in self.bus2.motors if m.startswith("right_arm")]
        self._virtual_right: dict[str, float] = {}
        if config.disable_right_arm:
            self._drop_motors(self.bus2, self._right_arm_names)

        self.left_arm_motors = [motor for motor in self.bus1.motors if motor.startswith("left_arm")]
        self.right_arm_motors = [motor for motor in self.bus2.motors if motor.startswith("right_arm")]
        self.head_motors = [motor for motor in self.bus1.motors if motor.startswith("head")]
        self.base_motors = [motor for motor in self.bus2.motors if motor.startswith("base")]
        self.cameras = make_cameras_from_configs(config.cameras)
        # Every run is saved to debug_logs/<time>_<script>/ (console + meta) -- see debug_logs.py.
        start_session()
        # Opt-in power telemetry: XLEROBOT_POWER_LOG=1 -> power.csv in that folder (see power_log.py).
        self._power_log = PowerLogger.from_env({"bus1": self.bus1, "bus2": self.bus2})
        # Arm/head goal ramp (staged soft start, then a speed cap) -- see slew_limit.py.
        # Built in connect() once the final motor lists are known.
        self._slew: GoalSlewLimiter | None = None

    @property
    def _state_ft(self) -> dict[str, type]:
        return dict.fromkeys(
            (
                "left_arm_shoulder_pan.pos",
                "left_arm_shoulder_lift.pos",
                "left_arm_elbow_flex.pos",
                "left_arm_wrist_flex.pos",
                "left_arm_wrist_roll.pos",
                "left_arm_gripper.pos",
                "right_arm_shoulder_pan.pos",
                "right_arm_shoulder_lift.pos",
                "right_arm_elbow_flex.pos",
                "right_arm_wrist_flex.pos",
                "right_arm_wrist_roll.pos",
                "right_arm_gripper.pos",
                "head_motor_1.pos",
                "head_motor_2.pos",
                "x.vel",
                "theta.vel",  # Only x and theta for differential drive
            ),
            float,
        )

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._state_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._state_ft

    @property
    def is_connected(self) -> bool:
        return self.bus1.is_connected and (self.bus2.is_connected or not self.bus2.motors) and all(
            cam.is_connected for cam in self.cameras.values()
        )

    @staticmethod
    def _drop_motors(bus: FeetechMotorsBus, names: list[str]) -> None:
        """Remove motors from a bus's active set.

        `MotorsBus.ids`/`.models`/`._has_different_ctrl_tables` are `@cached_property`s
        computed once from `bus.motors` and cached on first access (which happens as
        early as the bus's own `__init__`). Popping from `bus.motors` alone leaves those
        stale, so later handshakes/reads/writes keep using the pre-removal id list --
        clear the cache too so it recomputes from the now-pruned motor set.
        """
        for name in names:
            bus.motors.pop(name, None)
        for cached_attr in ("ids", "models", "_has_different_ctrl_tables"):
            bus.__dict__.pop(cached_attr, None)

    def _swap_ports_if_reversed(self) -> None:
        """Assign port1/port2 by which motors answer, not by USB plug-in order.

        /dev/ttyACM0/1 follow plug-in order, so a replug or board reset can swap them.
        Both arms use ids 1-6, so the arms themselves can't tell the boards apart --
        but each bus has ids only it carries (_BUS1_ONLY_IDS / _BUS2_ONLY_IDS: head vs
        base). Every such id is pinged on both ports, disabled/skipped motors included
        (pinging is harmless and they're often still wired). If ids answer only where the
        *other* bus should be, the ports are swapped for this session. Contradictory or
        no evidence leaves the config as-is with a warning.
        """
        import scservo_sdk as scs

        def answering(port: str, ids: set[int]) -> set[int]:
            ph = scs.PortHandler(port)
            try:
                if not ph.openPort():
                    return set()
                ph.setBaudRate(1_000_000)
                pk = scs.PacketHandler(0)
                return {i for i in ids if any(pk.ping(ph, i)[1] == scs.COMM_SUCCESS for _ in range(3))}
            except Exception:
                return set()
            finally:
                ph.closePort()

        b1_ids, b2_ids = set(self._BUS1_ONLY_IDS), set(self._BUS2_ONLY_IDS)
        on1 = answering(self.bus1.port, b1_ids | b2_ids)
        on2 = answering(self.bus2.port, b1_ids | b2_ids)
        as_configured = (on1 & b1_ids) | (on2 & b2_ids)
        reversed_ = (on1 & b2_ids) | (on2 & b1_ids)
        found = f"port1 '{self.bus1.port}' has ids {sorted(on1)}, port2 '{self.bus2.port}' has ids {sorted(on2)}"
        if reversed_ and not as_configured:
            logger.warning(
                f"{self}: {found} -- the USB boards enumerated the other way round "
                f"(bus1 = ids {sorted(b1_ids)}, bus2 = ids {sorted(b2_ids)}); swapping ports for this session."
            )
            # Everything bound to the serial port must move together: the port handler AND
            # the GroupSyncRead/GroupSyncWrite objects built on it in FeetechMotorsBus.__init__.
            # (Swapping only port_handler sent every sync_read/sync_write to the other board.)
            for attr in ("port", "port_handler", "sync_reader", "sync_writer"):
                a, b = getattr(self.bus1, attr), getattr(self.bus2, attr)
                setattr(self.bus1, attr, b)
                setattr(self.bus2, attr, a)
        elif reversed_ and as_configured:
            logger.warning(f"{self}: {found} -- contradictory, can't tell the boards apart; keeping config ports.")
        elif not as_configured:
            logger.warning(f"{self}: {found} -- no head/base id answered, can't verify ports; keeping config ports.")

    def _connect_bus_tolerant(self, bus: FeetechMotorsBus) -> None:
        """Connect a bus; if config.skip_missing_motors is set, a motor-check failure
        drops the unresponsive head/base motors instead of aborting the whole connection.
        A missing arm motor still raises -- arms are motion/safety-critical."""
        try:
            bus.connect()
        except RuntimeError as e:
            if not self.config.skip_missing_motors:
                raise
            # Only handle the "missing motor" case -- a motor that responds with the
            # wrong model number indicates real miswiring, not an absent/optional part,
            # so that still raises.
            missing_ids = {int(m) for m in re.findall(r"-\s+(\d+)\s+\(expected model", str(e))}
            if not missing_ids:
                raise
            missing_names = [name for name, motor in bus.motors.items() if motor.id in missing_ids]
            if any("_arm_" in name for name in missing_names):
                raise
            # bus.connect() already opened the port before the handshake failed, so the
            # port itself is usable -- just drop the unresponsive motors and finish setup.
            for name in missing_names:
                logger.warning(
                    f"{self}: motor '{name}' (id {bus.motors[name].id}) not found on {bus.port} -- "
                    f"skipping (skip_missing_motors=True). It will be absent from "
                    f"observations/actions for this session."
                )
            self._drop_motors(bus, missing_names)
            bus.set_timeout()

    def connect(self, calibrate: bool = True, interactive: bool = True) -> None:
        """interactive=False (services, remote host): never prompt. The calibration file is restored
        without asking, and a missing or unusable file raises instead of starting calibration."""
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self._swap_ports_if_reversed()
        self._connect_bus_tolerant(self.bus1)
        if self.bus2.motors:  # empty with disable_right_arm + disable_base: that board isn't needed
            self._connect_bus_tolerant(self.bus2)
        else:
            logger.warning(f"{self}: right arm and base disabled -- not using bus2 ({self.bus2.port}) at all.")
        if self.config.disable_right_arm:
            logger.warning(
                f"{self}: right arm DISABLED (XLEROBOT_DISABLE_RIGHT_ARM=1) -- its joints are virtual, "
                "observations echo the commanded goals. Don't record datasets like this."
            )

        # Motor dicts may have shrunk above -- refresh the derived per-group name lists.
        self.left_arm_motors = [motor for motor in self.bus1.motors if motor.startswith("left_arm")]
        self.right_arm_motors = [motor for motor in self.bus2.motors if motor.startswith("right_arm")]
        self.head_motors = [motor for motor in self.bus1.motors if motor.startswith("head")]
        self.base_motors = [motor for motor in self.bus2.motors if motor.startswith("base")]

        # Check if calibration file exists and ask user if they want to restore it
        if self.calibration_fpath.is_file():
            logger.info(f"Calibration file found at {self.calibration_fpath}")
            user_input = (
                input(
                    f"Press ENTER to restore calibration from file, or type 'c' and press ENTER to run manual calibration: "
                )
                if interactive
                else ""
            )
            if user_input.strip().lower() != "c":
                logger.info("Attempting to restore calibration from file...")
                try:
                    # Load calibration data into bus memory
                    self.bus1.calibration = {k: v for k, v in self.calibration.items() if k in self.bus1.motors}
                    self.bus2.calibration = {k: v for k, v in self.calibration.items() if k in self.bus2.motors}
                    logger.info("Calibration data loaded into bus memory successfully!")
                    
                    # Write calibration data to motors
                    self.bus1.write_calibration({k: v for k, v in self.calibration.items() if k in self.bus1.motors})
                    if self.bus2.motors:
                        self.bus2.write_calibration({k: v for k, v in self.calibration.items() if k in self.bus2.motors})
                    logger.info("Calibration restored successfully from file!")
                    
                except Exception as e:
                    logger.warning(f"Failed to restore calibration from file: {e}")
                    if not interactive:
                        raise RuntimeError(
                            f"{self}: couldn't restore calibration from {self.calibration_fpath} ({e}). "
                            "Calibrate with a local teleop script first."
                        ) from e
                    if calibrate:
                        logger.info("Proceeding with manual calibration...")
                        self.calibrate()
            else:
                logger.info("User chose manual calibration...")
                if calibrate:
                    self.calibrate()
        elif not interactive:
            raise RuntimeError(
                f"{self}: no calibration file at {self.calibration_fpath}. Calibration needs someone at the "
                "robot: run a local teleop script (e.g. examples/7_xlerobot_2wheels_teleop_joycon.py) once."
            )
        elif calibrate:
            logger.info("No calibration file found, proceeding with manual calibration...")
            self.calibrate()

        for cam in self.cameras.values():
            cam.connect()

        self.configure()
        if self._power_log:
            self._power_log.sample(force=True)  # right after torque-on
        self._start_slew_limiter()
        logger.info(f"{self} connected.")

    @property
    def is_calibrated(self) -> bool:
        return self.bus1.is_calibrated and (not self.bus2.motors or self.bus2.is_calibrated)

    def calibrate(self) -> None:
        logger.info(f"\nRunning calibration of {self}")
        ## calib left motors
        left_motors = self.left_arm_motors + self.head_motors
        left_label = "left arm and head motors" if self.head_motors else "left arm motors"
        self.bus1.disable_torque()
        for name in left_motors:
            self.bus1.write("Operating_Mode", name, OperatingMode.POSITION.value)
        input(
            f"Move {left_label} to the middle of their range of motion and press ENTER...."
        )
        homing_offsets = self.bus1.set_half_turn_homings(left_motors)
        homing_offsets.update(dict.fromkeys(self.right_arm_motors + self.base_motors, 0))

        print(
            f"Move all {left_label.replace('motors', 'joints')} sequentially through their "
            "entire ranges of motion.\nRecording positions. Press ENTER to stop..."
        )
        range_mins, range_maxes = self.bus1.record_ranges_of_motion(left_motors)
        
        calibration_left = {}
        for name, motor in self.bus1.motors.items():
            calibration_left[name] = MotorCalibration(
                id=motor.id,
                drive_mode=0,
                homing_offset=homing_offsets[name],
                range_min=range_mins[name],
                range_max=range_maxes[name],
            )
        
        self.bus1.write_calibration(calibration_left)
        
        # calib right motors (skipped entirely when the right arm and base are disabled)
        right_motors = self.right_arm_motors + self.base_motors
        calibration_right = {}
        if right_motors:
            homing_offsets = {}
            if self.right_arm_motors:
                self.bus2.disable_torque(self.right_arm_motors)
                for name in self.right_arm_motors:
                    self.bus2.write("Operating_Mode", name, OperatingMode.POSITION.value)
                input("Move right arm motors to the middle of their range of motion and press ENTER....")
                homing_offsets = self.bus2.set_half_turn_homings(self.right_arm_motors)
            homing_offsets.update(dict.fromkeys(self.base_motors, 0))
            full_turn_motor = [motor for motor in right_motors if "wheel" in motor]
            unknown_range_motors = [motor for motor in right_motors if motor not in full_turn_motor]
            range_mins, range_maxes = {}, {}
            if unknown_range_motors:
                print(
                    f"Move all right arm joints except '{full_turn_motor}' sequentially through their "
                    "entire ranges of motion.\nRecording positions. Press ENTER to stop..."
                )
                range_mins, range_maxes = self.bus2.record_ranges_of_motion(unknown_range_motors)
            for name in full_turn_motor:
                range_mins[name] = 0
                range_maxes[name] = 4095
            for name, motor in self.bus2.motors.items():
                calibration_right[name] = MotorCalibration(
                    id=motor.id,
                    drive_mode=0,
                    homing_offset=homing_offsets[name],
                    range_min=range_mins[name],
                    range_max=range_maxes[name],
                )
            self.bus2.write_calibration(calibration_right)
        # Merge into what's on file, so a disabled arm/head/base keeps its saved calibration.
        self.calibration = {**self.calibration, **calibration_left, **calibration_right}
        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)
        

    def configure(self):
        # Set-up arm actuators (position mode)
        # We assume that at connection time, arm is in a rest position,
        # and torque can be safely disabled to run calibration
        self.bus1.disable_torque()
        if self.bus2.motors:
            self.bus2.disable_torque()
        self.bus1.configure_motors()
        if self.bus2.motors:
            self.bus2.configure_motors()
        
        for name in self.left_arm_motors:
            self.bus1.write("Operating_Mode", name, OperatingMode.POSITION.value)
            # Set P_Coefficient to lower value to avoid shakiness (Default is 32)
            self.bus1.write("P_Coefficient", name, 16)
            # Set I_Coefficient and D_Coefficient to default value 0 and 32
            self.bus1.write("I_Coefficient", name, 0)
            self.bus1.write("D_Coefficient", name, 43)
        
        for name in self.head_motors:
            self.bus1.write("Operating_Mode", name, OperatingMode.POSITION.value)
            # Set P_Coefficient to lower value to avoid shakiness (Default is 32)
            self.bus1.write("P_Coefficient", name, 16)
            # Set I_Coefficient and D_Coefficient to default value 0 and 32
            self.bus1.write("I_Coefficient", name, 0)
            self.bus1.write("D_Coefficient", name, 43)
        
        for name in self.right_arm_motors:
            self.bus2.write("Operating_Mode", name, OperatingMode.POSITION.value)
            # Set P_Coefficient to lower value to avoid shakiness (Default is 32)
            self.bus2.write("P_Coefficient", name, 16)
            # Set I_Coefficient and D_Coefficient to default value 0 and 32
            self.bus2.write("I_Coefficient", name, 0)
            self.bus2.write("D_Coefficient", name, 43)
        
        for name in self.base_motors:
            self.bus2.write("Operating_Mode", name, OperatingMode.VELOCITY.value)
        
        
        # The servos keep their last goal through a torque-off. If the arms moved since (released from the
        # dashboard, pushed by hand), torque-on would snap them back to it: aim at where they are now.
        self._goal_to_present(self.bus1, self.left_arm_motors + self.head_motors)
        self._goal_to_present(self.bus2, self.right_arm_motors)

        # Retry: a status packet is occasionally lost as a neighbouring servo energizes,
        # and the upstream default (1 try) aborts the whole connect on that.
        self.bus1.enable_torque(num_retry=3)
        # Wheel motors (velocity mode) don't support Lock register — enable torque for arm motors only
        if self.right_arm_motors:
            self.bus2.enable_torque(self.right_arm_motors, num_retry=3)
        

    def setup_motors(self) -> None:
        for motor in chain(reversed(self.left_arm_motors), reversed(self.head_motors)):
            input(f"Connect the controller board to the '{motor}' motor only and press enter.")
            self.bus1.setup_motor(motor)
            print(f"'{motor}' motor id set to {self.bus1.motors[motor].id}")
        
        # Set up right arm motors
        for motor in chain(reversed(self.right_arm_motors), reversed(self.base_motors)):
            input(f"Connect the controller board to the '{motor}' motor only and press enter.")
            self.bus2.setup_motor(motor)
            print(f"'{motor}' motor id set to {self.bus2.motors[motor].id}")
        

    @staticmethod
    def _degps_to_raw(degps: float) -> int:
        steps_per_deg = 4096.0 / 360.0
        speed_in_steps = degps * steps_per_deg
        speed_int = int(round(speed_in_steps))
        # Cap the value to fit within signed 16-bit range (-32768 to 32767)
        if speed_int > 0x7FFF:
            speed_int = 0x7FFF  # 32767 -> maximum positive value
        elif speed_int < -0x8000:
            speed_int = -0x8000  # -32768 -> minimum negative value
        return speed_int

    @staticmethod
    def _raw_to_degps(raw_speed: int) -> float:
        steps_per_deg = 4096.0 / 360.0
        magnitude = raw_speed
        degps = magnitude / steps_per_deg
        return degps

    def _body_to_wheel_raw(
        self,
        x: float,
        theta: float,
        wheel_radius: float = None,
        wheelbase: float = None,
        max_raw: int = 3000,
    ) -> dict:
        """
        Convert desired body-frame velocities into wheel raw commands for differential drive.

        Parameters:
          x_cmd      : Linear velocity in x (m/s).
          theta_cmd  : Rotational velocity (deg/s).
          wheel_radius: Radius of each wheel (meters).
          wheelbase  : Distance between left and right wheels (meters).
          max_raw    : Maximum allowed raw command (ticks) per wheel.

        Returns:
          A dictionary with wheel raw commands:
             {"base_left_wheel": value, "base_right_wheel": value}.

        Notes:
          - Differential drive kinematics: only x and theta are controllable
          - y velocity is ignored (differential drive cannot move sideways)
        """
        if wheel_radius is None:
            wheel_radius = self.config.wheel_radius
        if wheelbase is None:
            wheelbase = self.config.wheelbase
            
        # Convert rotational velocity from deg/s to rad/s.
        theta_rad = theta * (np.pi / 180.0)
        
        # Differential drive kinematics
        # Left wheel speed = (v - ω*L/2) / r
        # Right wheel speed = (v + ω*L/2) / r
        left_wheel_speed = (x - theta_rad * wheelbase / 2) / wheel_radius
        right_wheel_speed = (x + theta_rad * wheelbase / 2) / wheel_radius
        
        # Convert wheel speeds from rad/s to deg/s.
        left_wheel_degps = left_wheel_speed * (180.0 / np.pi)
        right_wheel_degps = right_wheel_speed * (180.0 / np.pi)

        # Scaling
        steps_per_deg = 4096.0 / 360.0
        raw_floats = [abs(degps) * steps_per_deg for degps in [left_wheel_degps, right_wheel_degps]]
        max_raw_computed = max(raw_floats)
        if max_raw_computed > max_raw:
            scale = max_raw / max_raw_computed
            left_wheel_degps = left_wheel_degps * scale
            right_wheel_degps = right_wheel_degps * scale

        # Convert each wheel's angular speed (deg/s) to a raw integer.
        left_wheel_raw = self._degps_to_raw(left_wheel_degps)
        right_wheel_raw = self._degps_to_raw(right_wheel_degps)

        return {
            "base_left_wheel": left_wheel_raw,
            "base_right_wheel": right_wheel_raw,
        }

    def _wheel_raw_to_body(
        self,
        left_wheel_speed,
        right_wheel_speed,
        wheel_radius: float = None,
        wheelbase: float = None,
    ) -> dict[str, Any]:
        """
        Convert wheel raw command feedback back into body-frame velocities for differential drive.

        Parameters:
          left_wheel_speed  : Raw command for left wheel.
          right_wheel_speed : Raw command for right wheel.
          wheel_radius      : Radius of each wheel (meters).
          wheelbase         : Distance between left and right wheels (meters).

        Returns:
          A dict (x.vel, theta.vel) in m/s and deg/s
        """
        if wheel_radius is None:
            wheel_radius = self.config.wheel_radius
        if wheelbase is None:
            wheelbase = self.config.wheelbase

        # Convert each raw command back to an angular speed in deg/s.
        left_degps = self._raw_to_degps(left_wheel_speed)
        right_degps = self._raw_to_degps(right_wheel_speed)

        # Convert from deg/s to rad/s.
        left_radps = left_degps * (np.pi / 180.0)
        right_radps = right_degps * (np.pi / 180.0)
        
        # Compute each wheel's linear speed (m/s) from its angular speed.
        left_linear_speed = left_radps * wheel_radius
        right_linear_speed = right_radps * wheel_radius

        # Differential drive inverse kinematics
        # v = (v_left + v_right) / 2
        # ω = (v_right - v_left) / L
        x_vel = (left_linear_speed + right_linear_speed) / 2
        theta_rad = (right_linear_speed - left_linear_speed) / wheelbase
        theta_vel = theta_rad * (180.0 / np.pi)
        
        return {
            "x.vel": x_vel,
            "theta.vel": theta_vel,
        }  # m/s and deg/s
    
    def _from_keyboard_to_base_action(self, pressed_keys: np.ndarray):
        # Speed control
        if self.teleop_keys["speed_up"] in pressed_keys:
            self.speed_index = min(self.speed_index + 1, 2)
        if self.teleop_keys["speed_down"] in pressed_keys:
            self.speed_index = max(self.speed_index - 1, 0)
        speed_setting = self.speed_levels[self.speed_index]
        linear_speed = speed_setting["linear"]  # e.g. 0.1, 0.2, or 0.3
        angular_speed = speed_setting["angular"]  # e.g. 30, 60, or 90

        x_cmd = 0.0  # m/s forward/backward
        theta_cmd = 0.0  # deg/s rotation

        if self.teleop_keys["forward"] in pressed_keys:
            x_cmd += linear_speed
        if self.teleop_keys["backward"] in pressed_keys:
            x_cmd -= linear_speed
        if self.teleop_keys["rotate_left"] in pressed_keys:
            theta_cmd += angular_speed
        if self.teleop_keys["rotate_right"] in pressed_keys:
            theta_cmd -= angular_speed
            
        return {
            "x.vel": x_cmd, 
            "theta.vel": theta_cmd,
        }

    def _read_head_pos_soft(self) -> dict[str, float]:
        """Read head motor (ids 7/8) positions, tolerating a flaky bus.

        The head pan/tilt joints share bus1 with the left arm but are non-critical
        for teleop, so a dropped sync_read here shouldn't kill the whole session.
        Falls back to the last known-good reading (or 0.0 the very first time).
        Returns {} if the head motors were dropped entirely (skip_missing_motors / disable_head).
        """
        if not self.head_motors:
            return {}
        try:
            head_pos = self.bus1.sync_read("Present_Position", self.head_motors)
            self._last_head_pos = head_pos
            return head_pos
        except ConnectionError as e:
            logger.warning(f"{self}: head motors (ids 7/8) unreachable, holding last position: {e}")
            return self._last_head_pos or dict.fromkeys(self.head_motors, 0.0)

    def _read_base_vel_soft(self) -> dict[str, float]:
        """Read base wheel velocities, tolerating a partial/missing mobile base.

        Requires both wheels to compute a meaningful body velocity; if either is
        missing (skip_missing_motors / disable_base) or unreachable this cycle,
        reports zero velocity instead of raising.
        """
        if len(self.base_motors) < 2:
            return {"x.vel": 0.0, "theta.vel": 0.0}
        try:
            base_wheel_vel = self.bus2.sync_read("Present_Velocity", self.base_motors)
        except ConnectionError as e:
            logger.warning(f"{self}: base wheels unreachable, reporting zero velocity: {e}")
            return {"x.vel": 0.0, "theta.vel": 0.0}
        return self._wheel_raw_to_body(
            base_wheel_vel["base_left_wheel"],
            base_wheel_vel["base_right_wheel"],
        )

    def _virtual_right_pos(self) -> dict[str, float]:
        """disable_right_arm: report the last commanded goal (0.0 before any) as each joint's position."""
        if not self.config.disable_right_arm:
            return {}
        return {n: self._virtual_right.get(n, 0.0) for n in self._right_arm_names}

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        if self._power_log:
            self._power_log.sample()

        # Read actuators position for arm and vel for base
        start = time.perf_counter()
        left_arm_pos = self.bus1.sync_read("Present_Position", self.left_arm_motors)
        right_arm_pos = (
            self.bus2.sync_read("Present_Position", self.right_arm_motors)
            if self.right_arm_motors
            else self._virtual_right_pos()
        )
        head_pos = self._read_head_pos_soft()
        base_vel = self._read_base_vel_soft()

        left_arm_state = {f"{k}.pos": v for k, v in left_arm_pos.items()}
        right_arm_state = {f"{k}.pos": v for k, v in right_arm_pos.items()}
        head_state = {f"{k}.pos": v for k, v in head_pos.items()}
        # Combine all arm and head states
        obs_dict = {**left_arm_state, **right_arm_state, **head_state, **base_vel}

        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")

        # Capture images from cameras
        for cam_key, cam in self.cameras.items():
            start = time.perf_counter()
            obs_dict[cam_key] = cam.async_read()
            dt_ms = (time.perf_counter() - start) * 1e3
            logger.debug(f"{self} read {cam_key}: {dt_ms:.1f}ms")

        return obs_dict

    def _start_slew_limiter(self) -> None:
        """Seed the goal ramp from the joints' real positions, so the first move after
        connect starts where the arm is instead of jumping (power-bank inrush trip)."""
        pos = lambda names: [f"{n}.pos" for n in names]  # noqa: E731
        self._slew = GoalSlewLimiter.from_env(
            left=pos(self.left_arm_motors) + pos(self.head_motors), right=pos(self.right_arm_motors)
        )
        seed: dict[str, float] = {}
        for bus, names in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors)):
            if not names:
                continue
            try:
                seed.update({f"{k}.pos": v for k, v in bus.sync_read("Present_Position", names).items()})
            except ConnectionError as e:
                logger.warning(f"{self}: couldn't read start positions on {bus.port}, that arm won't be ramped: {e}")
        if self.head_motors:
            self._read_head_pos_soft()
            seed.update({f"{k}.pos": v for k, v in self._last_head_pos.items()})  # only if the read succeeded
        self._slew.seed(seed)

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """Command xlerobot_2wheels to move to a target joint configuration.

        The relative action magnitude may be clipped depending on the configuration parameter
        `max_relative_target`. In this case, the action sent differs from original action.
        Thus, this function always returns the action actually sent.

        Raises:
            RobotDeviceNotConnectedError: if robot is not connected.

        Returns:
            np.ndarray: the action sent to the motors, potentially clipped.
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        
        left_arm_pos = {k: v for k, v in action.items() if k.startswith("left_arm_") and k.endswith(".pos")}
        right_arm_pos = {k: v for k, v in action.items() if k.startswith("right_arm_") and k.endswith(".pos")}
        virtual_right = {}
        if self.config.disable_right_arm:
            # Virtual right arm: remember the goal as the joint's "position", write nothing.
            self._virtual_right.update({k.removesuffix(".pos"): v for k, v in right_arm_pos.items()})
            virtual_right, right_arm_pos = right_arm_pos, {}
        head_pos = {k: v for k, v in action.items() if k.startswith("head_") and k.endswith(".pos")}
        # Drop any head target the caller still sends if head motors were skipped
        # (skip_missing_motors / disable_head) -- there's nothing to write it to.
        head_pos = {k: v for k, v in head_pos.items() if k.replace(".pos", "") in self.head_motors}
        base_goal_vel = {k: v for k, v in action.items() if k.endswith(".vel")}
        # Differential drive needs both wheels; driving just one would only spin the
        # robot in place, so skip the base entirely if it's partial/missing.
        if len(self.base_motors) == 2:
            base_wheel_goal_vel = self._body_to_wheel_raw(
                base_goal_vel.get("x.vel", 0.0),
                base_goal_vel.get("theta.vel", 0.0),
            )
        else:
            base_wheel_goal_vel = {}
        
        
        if self.config.max_relative_target is not None:
            # Read present positions for left arm, right arm, and head
            present_pos_left = self.bus1.sync_read("Present_Position", self.left_arm_motors)
            present_pos_right = (
                self.bus2.sync_read("Present_Position", self.right_arm_motors) if self.right_arm_motors else {}
            )
            present_pos_head = self._read_head_pos_soft()

            # Combine all present positions
            present_pos = {**present_pos_left, **present_pos_right, **present_pos_head}

            # Ensure safe goal position for each arm and head
            goal_present_pos = {
                key: (g_pos, present_pos[key]) for key, g_pos in chain(left_arm_pos.items(), right_arm_pos.items(), head_pos.items())
            }
            safe_goal_pos = ensure_safe_goal_position(goal_present_pos, self.config.max_relative_target)

            # Update the action with the safe goal positions
            left_arm_pos = {k: v for k, v in safe_goal_pos.items() if k in left_arm_pos}
            right_arm_pos = {k: v for k, v in safe_goal_pos.items() if k in right_arm_pos}
            head_pos = {k: v for k, v in safe_goal_pos.items() if k in head_pos}
        
        if self._slew is not None:
            limited = self._slew.limit({**left_arm_pos, **right_arm_pos, **head_pos})
            left_arm_pos = {k: limited[k] for k in left_arm_pos}
            right_arm_pos = {k: limited[k] for k in right_arm_pos}
            head_pos = {k: limited[k] for k in head_pos}

        left_arm_pos_raw = {k.replace(".pos", ""): v for k, v in left_arm_pos.items()}
        right_arm_pos_raw = {k.replace(".pos", ""): v for k, v in right_arm_pos.items()}
        head_pos_raw = {k.replace(".pos", ""): v for k, v in head_pos.items()}
        
        # Only sync_write if there are motors to write to
        if left_arm_pos_raw:
            self.bus1.sync_write("Goal_Position", left_arm_pos_raw)
        if right_arm_pos_raw:
            self.bus2.sync_write("Goal_Position", right_arm_pos_raw)
        if head_pos_raw:
            try:
                self.bus1.sync_write("Goal_Position", head_pos_raw)
            except ConnectionError as e:
                logger.warning(f"{self}: head motors (ids 7/8) unreachable, skipping head move: {e}")
        if base_wheel_goal_vel:
            self.bus2.sync_write("Goal_Velocity", base_wheel_goal_vel)
        return {
            **left_arm_pos,
            **right_arm_pos,
            **virtual_right,
            **head_pos,
            **base_goal_vel,
        }

    # ------------------------------------------------------------------ recovery (remote host)
    # Used by the remote-teleop supervisor (remote/supervisor.py) so a bus dropout is recovered
    # in place instead of ending the session. Not used by the local teleop scripts.

    def bus_by_name(self, name: str) -> FeetechMotorsBus:
        return {"bus1": self.bus1, "bus2": self.bus2}[name]

    def active_buses(self) -> dict[str, FeetechMotorsBus]:
        return {n: b for n, b in (("bus1", self.bus1), ("bus2", self.bus2)) if b.motors}

    def probe_bus(self, name: str) -> bool:
        """True if every arm motor on that bus answers a position read right now."""
        bus = self.bus_by_name(name)
        arm = [m for m in bus.motors if "_arm_" in m] or list(bus.motors)
        if not arm or not bus.is_connected:
            return False
        try:
            bus.sync_read("Present_Position", arm, num_retry=1)
            return True
        except Exception:
            return False

    def _find_port_for(self, name: str) -> str | None:
        """The serial port carrying this bus now: its configured port if the bus's own ids answer
        there, else another /dev/ttyACM* not held by the other bus (USB re-enumeration after a
        replug can rename ttyACM1 -> ttyACM2)."""
        import glob

        import scservo_sdk as scs

        bus = self.bus_by_name(name)
        other = self.bus2 if name == "bus1" else self.bus1
        only_ids = self._BUS1_ONLY_IDS if name == "bus1" else self._BUS2_ONLY_IDS
        arm_ids = [m.id for n, m in bus.motors.items() if "_arm_" in n]
        candidates = [bus.port] + sorted(p for p in glob.glob("/dev/ttyACM*") if p not in (bus.port, other.port))
        for port in candidates:
            ph = scs.PortHandler(port)
            try:
                if not ph.openPort():
                    continue
                ph.setBaudRate(1_000_000)
                pk = scs.PacketHandler(0)
                answers = {i for i in set(only_ids) | set(arm_ids) if any(pk.ping(ph, i)[1] == scs.COMM_SUCCESS for _ in range(2))}
            except Exception:
                continue
            finally:
                ph.closePort()
            # The configured port only needs its arm to answer; a different port must also show
            # this bus's own ids (both arms are ids 1-6, so arm ids alone can't tell boards apart).
            if set(arm_ids) <= answers and (port == bus.port or answers & set(only_ids)):
                return port
        return None

    @staticmethod
    def _goal_to_present(bus: FeetechMotorsBus, motors: list[str]) -> None:
        if motors:  # raw values: normalizing would clip a joint resting outside its calibrated range
            present = bus.sync_read("Present_Position", motors, normalize=False, num_retry=3)
            bus.sync_write("Goal_Position", present, normalize=False, num_retry=3)

    def release_arms(self) -> None:
        """Torque off on both arms (they go limp). Head and wheels are left alone. Don't write arm goals
        until hold_arms(): on these servos a goal write may switch torque back on."""
        for bus, motors in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors)):
            if motors:
                bus.disable_torque(motors, num_retry=3)

    def hold_arms(self) -> None:
        """Torque back on, holding both arms wherever they are now."""
        for bus, motors in ((self.bus1, self.left_arm_motors), (self.bus2, self.right_arm_motors)):
            if not motors:
                continue
            self._goal_to_present(bus, motors)
            bus.enable_torque(motors, num_retry=3)
            if self._slew is not None:
                present = bus.sync_read("Present_Position", motors, num_retry=3)
                self._slew.seed({f"{k}.pos": v for k, v in present.items()})

    def _configure_bus(self, name: str) -> None:
        """configure() for one bus. Before torque-on, Goal_Position is set to the present
        position so a servo that power-cycled (goal reset) or kept an old goal can't jump."""
        bus = self.bus_by_name(name)
        bus.disable_torque(num_retry=2)
        bus.configure_motors()
        pos_motors = [m for m in bus.motors if not m.startswith("base")]
        for m in pos_motors:
            bus.write("Operating_Mode", m, OperatingMode.POSITION.value)
            bus.write("P_Coefficient", m, 16)
            bus.write("I_Coefficient", m, 0)
            bus.write("D_Coefficient", m, 43)
        for m in bus.motors:
            if m.startswith("base"):
                bus.write("Operating_Mode", m, OperatingMode.VELOCITY.value)
        if pos_motors:
            present = bus.sync_read("Present_Position", pos_motors, num_retry=2)
            bus.sync_write("Goal_Position", present, num_retry=2)
        if name == "bus1":
            bus.enable_torque(num_retry=3)
        elif self.right_arm_motors:
            bus.enable_torque(self.right_arm_motors, num_retry=3)
        if self._slew is not None and pos_motors:
            self._slew.seed({f"{k}.pos": v for k, v in present.items()})

    def reconnect_bus(self, name: str) -> None:
        """Close and reopen one bus (finding it again if its port was renamed), check its motors,
        reconfigure it and torque its arm on at the present pose. Raises if it isn't back yet;
        the caller retries with backoff."""
        bus = self.bus_by_name(name)
        try:
            bus.port_handler.closePort()
        except Exception:
            pass
        port = self._find_port_for(name)
        if port is None:
            raise ConnectionError(f"{name}: no serial port answers with its motors yet")
        if port != bus.port:
            logger.warning(f"{self}: {name} moved from {bus.port} to {port} (USB re-enumerated)")
            bus.port = port
            bus.port_handler.setPortName(port)
        self._connect_bus_tolerant(bus)
        if name == "bus1":
            self.head_motors = [m for m in self.bus1.motors if m.startswith("head")]
        else:
            self.base_motors = [m for m in self.bus2.motors if m.startswith("base")]
        self._configure_bus(name)
        logger.warning(f"{self}: {name} ({bus.port}) reconnected and reconfigured")

    def stop_base(self):
        if not self.base_motors:
            return
        self.bus2.sync_write("Goal_Velocity", dict.fromkeys(self.base_motors, 0), num_retry=5)
        logger.info("Base motors stopped")

    def disconnect(self):
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # Best effort all the way down: disconnect() usually runs from a `finally:` after a
        # bus already went silent (e.g. power cut). Raising here would bury the real error
        # under a second traceback and leave the other bus/port open, so log and carry on.
        if self._power_log:
            self._power_log.sample(force=True)
            self._power_log.close()
        try:
            self.stop_base()
        except Exception as e:
            logger.warning(f"{self}: couldn't stop base wheels on disconnect: {e}")
        for bus in (self.bus1, self.bus2):
            self._disconnect_bus_soft(bus)
        for cam in self.cameras.values():
            try:
                cam.disconnect()
            except Exception as e:
                logger.warning(f"{self}: camera disconnect failed: {e}")

        logger.info(f"{self} disconnected.")

    def _disconnect_bus_soft(self, bus: FeetechMotorsBus) -> None:
        if not bus.is_connected:
            return
        try:
            bus.disconnect(self.config.disable_torque_on_disconnect)
            return
        except Exception as e:
            logger.warning(
                f"{self}: couldn't disable torque on {bus.port} ({e}). Motors there may still be "
                f"energized -- power-cycle that board if they are."
            )
        try:
            bus.port_handler.closePort()
        except Exception:
            pass
