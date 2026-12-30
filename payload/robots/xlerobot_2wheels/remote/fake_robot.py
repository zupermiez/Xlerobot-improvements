"""Stand-in for XLerobot2Wheels with the same surface the supervisor uses, for offline tests and
`--fake` runs of the host. Joints follow their goals instantly. Faults are injected from tests:
`fail_bus("bus2", n)` makes the next n operations touching bus2 raise ConnectionError, and
`unplug("bus2")` keeps it failing until `replug("bus2")`."""

from __future__ import annotations

import threading

ARM = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


class _FakeBus:
    def __init__(self, motors: list[str]):
        self.motors = {m: None for m in motors}
        self.is_connected = True


class FakeXLerobot2Wheels:
    name = "fake_xlerobot_2wheels"

    def __init__(self, speed_levels=None, with_head: bool = True):
        self.speed_levels = speed_levels or [
            {"linear": 0.1, "angular": 30}, {"linear": 0.2, "angular": 60}, {"linear": 0.3, "angular": 90}]
        self.left_arm_motors = [f"left_arm_{j}" for j in ARM]
        self.right_arm_motors = [f"right_arm_{j}" for j in ARM]
        self.head_motors = ["head_motor_1", "head_motor_2"] if with_head else []
        self.base_motors = ["base_left_wheel", "base_right_wheel"]
        self.bus1 = _FakeBus(self.left_arm_motors + self.head_motors)
        self.bus2 = _FakeBus(self.right_arm_motors + self.base_motors)
        self.pos = {f"{m}.pos": 0.0 for m in self.left_arm_motors + self.right_arm_motors + self.head_motors}
        self.vel = {"x.vel": 0.0, "theta.vel": 0.0}
        self.is_connected = False
        self.actions: list[dict] = []
        self.base_stops = 0
        self.arms_torque = True
        self.reconnects: dict[str, int] = {"bus1": 0, "bus2": 0}
        self._fail = {"bus1": 0, "bus2": 0}
        self._unplugged = set()
        self.registers = {"Present_Temperature": 31, "Present_Voltage": 120, "Present_Current": 10,
                          "Present_Load": 5, "Status": 0}
        self._lock = threading.Lock()

    # fault injection
    def fail_bus(self, name: str, n: int = 1) -> None:
        self._fail[name] += n

    def unplug(self, name: str) -> None:
        self._unplugged.add(name)
        self.bus_by_name(name).is_connected = False

    def replug(self, name: str) -> None:
        self._unplugged.discard(name)

    def _check(self, name: str) -> None:
        if name in self._unplugged:
            raise ConnectionError(f"[fake] {name}: There is no status packet!")
        if self._fail[name] > 0:
            self._fail[name] -= 1
            raise ConnectionError(f"[fake] {name}: Incorrect status packet!")

    # robot surface
    def connect(self, calibrate: bool = True, interactive: bool = True) -> None:
        self.is_connected = True

    def disconnect(self) -> None:
        self.is_connected = False

    def get_observation(self) -> dict:
        self._check("bus1")
        self._check("bus2")
        return {**self.pos, **self.vel}

    def send_action(self, action: dict) -> dict:
        self._check("bus1")
        self._check("bus2")
        with self._lock:
            self.actions.append(dict(action))
            if len(self.actions) > 2000:
                del self.actions[:1000]
        for k, v in action.items():
            if "_arm_" in k and not self.arms_torque:
                raise AssertionError(f"arm goal written while the arms are released: {k}")
            if k.endswith(".pos") and k in self.pos:
                self.pos[k] = float(v)
            elif k in self.vel:
                self.vel[k] = float(v)
        return action

    def stop_base(self) -> None:
        self._check("bus2")
        self.vel = {"x.vel": 0.0, "theta.vel": 0.0}
        self.base_stops += 1

    def release_arms(self) -> None:
        self._check("bus1")
        self._check("bus2")
        self.arms_torque = False

    def hold_arms(self) -> None:
        self._check("bus1")
        self._check("bus2")
        self.arms_torque = True

    def bus_by_name(self, name: str):
        return {"bus1": self.bus1, "bus2": self.bus2}[name]

    def active_buses(self) -> dict:
        return {"bus1": self.bus1, "bus2": self.bus2}

    def probe_bus(self, name: str) -> bool:
        try:
            self._check(name)
            return True
        except ConnectionError:
            return False

    def reconnect_bus(self, name: str) -> None:
        self._check(name)
        self.bus_by_name(name).is_connected = True
        self.arms_torque = True
        self.reconnects[name] += 1

    def read_register(self, bus_name: str, register: str) -> dict[str, int]:
        self._check(bus_name)
        return dict.fromkeys(self.bus_by_name(bus_name).motors, self.registers[register])
