#!/usr/bin/env python
"""Read-only Feetech STS3215 scan: find every servo on a port at every baud rate and dump its registers.

Writes nothing. Use it to check a spare servo (alone on a board) before fitting it: ID, baud, mode, and
whether its protection values match the joint it replaces (arm joints: Max_Torque 1000,
Protection_Current 310, Overload_Torque 80; lerobot's gripper values are 500 / 250 / 25).
Only one program may hold the port: close teleop, motor_dashboard and web servo tools first.

    python examples/servo_scan.py /dev/ttyACM0            # all IDs, all bauds, decoded registers
    python examples/servo_scan.py /dev/ttyACM0 --id 3     # one servo at 1 Mbps
    python examples/servo_scan.py /dev/ttyACM0 --raw      # also print the raw hex block
"""
import argparse
import time

import scservo_sdk as scs

BAUDS = {1_000_000: 0, 500_000: 1, 250_000: 2, 128_000: 3, 115_200: 4, 57_600: 5, 38_400: 6, 19_200: 7}
# (address, size, name, decode) -- names follow lerobot's STS_SMS_SERIES_CONTROL_TABLE
REGS = [
    (0, 1, "Firmware_Major", None), (1, 1, "Firmware_Minor", None), (3, 2, "Model_Number", None),
    (5, 1, "ID", None), (6, 1, "Baud_Rate", "baud"), (7, 1, "Return_Delay_Time", None),
    (8, 1, "Response_Status_Level", None), (9, 2, "Min_Position_Limit", None), (11, 2, "Max_Position_Limit", None),
    (13, 1, "Max_Temperature_Limit C", None), (14, 1, "Max_Voltage_Limit", "dV"), (15, 1, "Min_Voltage_Limit", "dV"),
    (16, 2, "Max_Torque_Limit", None), (18, 1, "Phase", "hex"), (19, 1, "Unloading_Condition", "hex"),
    (20, 1, "LED_Alarm_Condition", "hex"), (21, 1, "P_Coefficient", None), (22, 1, "D_Coefficient", None),
    (23, 1, "I_Coefficient", None), (24, 2, "Minimum_Startup_Force", None), (26, 1, "CW_Dead_Zone", None),
    (27, 1, "CCW_Dead_Zone", None), (28, 2, "Protection_Current", "mA"), (30, 1, "Angular_Resolution", None),
    (31, 2, "Homing_Offset", "s11"), (33, 1, "Operating_Mode", "mode"), (34, 1, "Protective_Torque %", None),
    (35, 1, "Protection_Time", "x10ms"), (36, 1, "Overload_Torque %", None), (37, 1, "Velocity_P", None),
    (38, 1, "Over_Current_Protection_Time", "x10ms"), (39, 1, "Velocity_I", None),
    (40, 1, "Torque_Enable", None), (41, 1, "Acceleration", None), (42, 2, "Goal_Position", "s15"),
    (44, 2, "Goal_Time", None), (46, 2, "Goal_Velocity", "s15"), (48, 2, "Torque_Limit", None), (55, 1, "Lock", None),
    (56, 2, "Present_Position", "s15"), (58, 2, "Present_Velocity", "s15"), (60, 2, "Present_Load", "s10"),
    (62, 1, "Present_Voltage", "dV"), (63, 1, "Present_Temperature C", None), (65, 1, "Status", "hex"),
    (66, 1, "Moving", None), (69, 2, "Present_Current", "mA"),
]
MODES = {0: "position", 1: "velocity (wheel)", 2: "PWM", 3: "step"}


def decode(v, how):
    if how == "baud":
        return f"{v} = {next((b for b, k in BAUDS.items() if k == v), '?')}"
    if how == "dV":
        return f"{v} = {v / 10:.1f} V"
    if how == "mA":
        return f"{v} = {v * 6.5:.0f} mA"
    if how == "x10ms":
        return f"{v} = {v * 10} ms"
    if how == "hex":
        return f"0x{v:02x}"
    if how == "mode":
        return f"{v} = {MODES.get(v, '?')}"
    if how and how.startswith("s"):
        bit = int(how[1:])
        return str(-(v & ~(1 << bit)) if v & (1 << bit) else v)
    return str(v)


def dump(pk, ph, sid, raw):
    for _ in range(5):  # replies can be flaky (e.g. right after an EEPROM write): retry, check the result
        data, res, err = pk.readTxRx(ph, sid, 0, 71)
        if res == scs.COMM_SUCCESS and len(data) == 71:
            break
        time.sleep(0.05)
    else:
        print(f"  id {sid}: register read failed (result {res})")
        return
    print(f"  id {sid}  (servo error byte {err})")
    for addr, size, name, how in REGS:
        v = data[addr] | (data[addr + 1] << 8 if size == 2 else 0)
        print(f"    {addr:3d}  {name:<30} {decode(v, how)}")
    if raw:
        for row in range(0, 71, 16):
            print(f"    {row:3d}: " + " ".join(f"{b:02x}" for b in data[row:row + 16]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--id", type=int, help="only this ID, at 1 Mbps")
    ap.add_argument("--raw", action="store_true")
    a = ap.parse_args()
    ph, pk = scs.PortHandler(a.port), scs.PacketHandler(0)  # protocol 0 for STS (1 swaps the byte order)
    if not ph.openPort():
        raise SystemExit(f"can't open {a.port}")
    try:
        for baud in ([1_000_000] if a.id is not None else BAUDS):
            ph.setBaudRate(baud)
            ids = [a.id] if a.id is not None else [i for i in range(254) if pk.ping(ph, i)[1] == scs.COMM_SUCCESS]
            if a.id is None:
                print(f"baud {baud}: ids {ids}")
            for sid in ids:
                dump(pk, ph, sid, a.raw)
    finally:
        ph.closePort()


if __name__ == "__main__":
    main()
