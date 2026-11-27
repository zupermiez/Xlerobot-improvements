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

from dataclasses import dataclass, field

from lerobot.cameras.configs import CameraConfig, Cv2Rotation, ColorMode
from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
from lerobot.cameras.realsense import RealSenseCamera, RealSenseCameraConfig

from ..config import RobotConfig


def xlerobot_2wheels_cameras_config() -> dict[str, CameraConfig]:
    return {
        # "left_wrist": OpenCVCameraConfig(
        #     index_or_path="/dev/video0", fps=30, width=640, height=480, rotation=Cv2Rotation.NO_ROTATION
        # ),

        # "right_wrist": OpenCVCameraConfig(
        #     index_or_path="/dev/video2", fps=30, width=640, height=480, rotation=Cv2Rotation.NO_ROTATION
        # ),  

        # "head(RGDB)": OpenCVCameraConfig(
        #     index_or_path="/dev/video2", fps=30, width=640, height=480, rotation=Cv2Rotation.NO_ROTATION
        # ),                     
        
        # "head": RealSenseCameraConfig(
        #     serial_number_or_name="125322060037",  # Replace with camera SN
        #     fps=30,
        #     width=1280,
        #     height=720,
        #     color_mode=ColorMode.BGR, # Request BGR output
        #     rotation=Cv2Rotation.NO_ROTATION,
        #     use_depth=True
        # ),
    }


@RobotConfig.register_subclass("xlerobot_2wheels")
@dataclass
class XLerobot2WheelsConfig(RobotConfig):
    
    port1: str = "/dev/ttyACM0"  # port to connect to the bus (so101 + head camera)
    port2: str = "/dev/ttyACM1"  # port to connect to the bus (arms + 2 wheels)
    disable_torque_on_disconnect: bool = True

    # If True, a head/base motor that doesn't respond during connect() is dropped instead
    # of raising and aborting the whole connection -- useful for a partial build (e.g. no
    # head, or no mobile base yet). Dropped motors are simply absent from observations/
    # actions for the rest of the session; a warning is logged for each one skipped.
    # A missing arm motor still raises.
    skip_missing_motors: bool = False

    # Proactively exclude the head/base motors even if they DO respond -- unlike
    # skip_missing_motors (which only reacts to a motor that fails to answer), these
    # skip the head/base outright: no handshake expectation, no calibration prompt for
    # them. Use when you have the hardware but don't want to deal with it right now.
    disable_head: bool = False
    disable_base: bool = False
    # Leave the right arm's servos alone (e.g. a faulty servo) and teleop with the left arm only.
    # Its joints become virtual: observations echo the last commanded goals, so scripts written for
    # two arms keep working. Don't record datasets with it. Arm motors are still never auto-skipped.
    disable_right_arm: bool = False

    # `max_relative_target` limits the magnitude of the relative positional target vector for safety purposes.
    # Set this to a positive scalar to have the same value for all motors, or a list that is the same length as
    # the number of motors in your follower arms.
    max_relative_target: int | None = None

    cameras: dict[str, CameraConfig] = field(default_factory=xlerobot_2wheels_cameras_config)

    # Set to `True` for backward compatibility with previous policies/dataset
    use_degrees: bool = False

    # Differential drive parameters
    wheel_radius: float = 0.05  # Wheel radius in meters
    wheelbase: float = 0.25     # Distance between left and right wheels in meters

    teleop_keys: dict[str, str] = field(
        default_factory=lambda: {
            # Movement (differential drive)
            "forward": "i",
            "backward": "k",
            "rotate_left": "u",
            "rotate_right": "o",
            # Speed control
            "speed_up": "n",
            "speed_down": "m",
            # quit teleop
            "quit": "b",
        }
    )



@dataclass
class XLerobot2WheelsHostConfig:
    # Network Configuration
    port_zmq_cmd: int = 5555
    port_zmq_observations: int = 5556

    # Duration of the application
    connection_time_s: int = 3600

    # Watchdog: stop the robot if no command is received for over 0.5 seconds.
    watchdog_timeout_ms: int = 500

    # If robot jitters decrease the frequency and monitor cpu load with `top` in cmd
    max_loop_freq_hz: int = 30

@RobotConfig.register_subclass("xlerobot_2wheels_client")
@dataclass
class XLerobot2WheelsClientConfig(RobotConfig):
    # Network Configuration
    remote_ip: str
    port_zmq_cmd: int = 5555
    port_zmq_observations: int = 5556

    # Differential drive parameters
    wheel_radius: float = 0.05  # Wheel radius in meters
    wheelbase: float = 0.25     # Distance between left and right wheels in meters

    teleop_keys: dict[str, str] = field(
        default_factory=lambda: {
            # Movement (differential drive)
            "forward": "i",
            "backward": "k",
            "rotate_left": "u",
            "rotate_right": "o",
            # Speed control
            "speed_up": "n",
            "speed_down": "m",
            # quit teleop
            "quit": "b",
        }
    )

    cameras: dict[str, CameraConfig] = field(default_factory=xlerobot_2wheels_cameras_config)

    polling_timeout_ms: int = 15
    connect_timeout_s: int = 5
