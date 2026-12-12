"""Robot side of remote teleop (run on the robot laptop, or as the systemd service).
See src/lerobot/robots/xlerobot_2wheels/remote/host.py and Xlerobot-improvements/docs/remote_teleop.md."""
from lerobot.robots.xlerobot_2wheels.remote.host import main

if __name__ == "__main__":
    main()
