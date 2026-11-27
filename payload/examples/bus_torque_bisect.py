#!/usr/bin/env python
"""Find which servo knocks a Feetech bus offline when its torque comes on.

Torques up the arm motors on ONE bus one at a time. Each one holds the position
it is already in (Goal_Position = Present_Position first), so nothing should
move. Every motor on the bus is polled at ~50 Hz, and the script reports the
first motor whose torque-on makes the bus stop answering or garble replies.
Prints per-motor temperature / current / status flags as it goes. Torque is
switched back off on every motor at the end, on Ctrl-C, or on failure.

Usage (close teleop/dashboard first -- one process per port):
    python examples/bus_torque_bisect.py                  # auto: the bus with wheel id 9
    python examples/bus_torque_bisect.py --port /dev/ttyACM0 --ids 3 1 2 4 5 6 --hold 5
    python examples/bus_torque_bisect.py --with-wheels    # also stream Goal_Velocity=0 to 9/10 at the end

Cross-bus test (does motion on one board break the other?), two terminals:
    python examples/bus_torque_bisect.py --port /dev/ttyACM0 --hold 40              # watch the wheel bus
    python examples/bus_torque_bisect.py --port /dev/ttyACM1 --ids 1 2 3 4 5 6 --wiggle 2 --hold 20
--wiggle ID: after all --ids hold torque, swing that motor +-amp ticks around
where it is (slow sine, 4 s period) for --hold seconds while the bus is watched.

The arm should be resting in a pose it can hold. When torque comes off at the
end it goes limp and may sag under gravity.
"""

import argparse
import glob
import sys
import time

import scservo_sdk as scs
import serial

BAUD = 1_000_000
ADDR_TORQUE, ADDR_GOAL, ADDR_GOAL_VEL, ADDR_PRESENT = 40, 42, 46, 56
LIVE_LEN = 15  # 56..70: pos, speed, load, volt, temp, regwrite, status, moving, -, -, current
STATUS = {0: "VOLT", 1: "SENSOR", 2: "TEMP", 3: "CURRENT", 4: "ANGLE", 5: "OVERLOAD"}
RESULT = {scs.COMM_RX_TIMEOUT: "timeout", scs.COMM_RX_CORRUPT: "CORRUPT", scs.COMM_TX_FAIL: "tx fail"}


def u16(b, i):
    return b[i] | (b[i + 1] << 8)


def flags(bits):
    return "+".join(n for b, n in STATUS.items() if bits & (1 << b)) or "-"


class Bus:
    def __init__(self, port):
        self.ph = scs.PortHandler(port)
        if not (self.ph.openPort() and self.ph.setBaudRate(BAUD)):
            sys.exit(f"can't open {port} (in use? teleop/dashboard still running?)")
        self.pk = scs.PacketHandler(0)

    def ping(self, i):
        return self.pk.ping(self.ph, i)[1] == scs.COMM_SUCCESS

    def live(self, i):
        try:
            data, res, _ = self.pk.readTxRx(self.ph, i, ADDR_PRESENT, LIVE_LEN)
        except serial.SerialException:  # another process on the port, or USB gone
            self.ph.ser.reset_input_buffer()
            return None, "serial"
        if res != scs.COMM_SUCCESS or len(data) != LIVE_LEN:
            return None, RESULT.get(res, str(res))
        cur = u16(data, 13)
        cur = -(cur & 0x7FFF) if cur & 0x8000 else cur
        return {"pos": u16(data, 0), "volt": data[6] / 10, "temp": data[7], "status": data[9],
                "ma": abs(cur) * 6.5}, None

    def write1(self, i, addr, val):
        return self.pk.write1ByteTxRx(self.ph, i, addr, val)[0] == scs.COMM_SUCCESS

    def write2(self, i, addr, val):
        return self.pk.write2ByteTxRx(self.ph, i, addr, val)[0] == scs.COMM_SUCCESS


def find_port():
    for p in sorted(glob.glob("/dev/ttyACM*")):
        b = Bus(p)
        hit = b.ping(9)
        b.ph.closePort()
        if hit:
            return p
    sys.exit("no port answers wheel id 9 -- pass --port")


MAX_TEMP_C = 60  # abort a hold before the servo's own ~70 C protection; --max-temp to change


def poll(bus, ids, seconds, label, each_cycle=None):
    """Poll all ids for `seconds`. Returns (ok, summary lines). ok=False on a dead/garbled bus."""
    t_end = time.time() + seconds
    fails = {i: {} for i in ids}
    peak = {i: {"ma": 0.0, "temp": 0, "vmin": 99.0, "status": 0} for i in ids}
    streak, cycles = 0, 0
    hot = []
    while time.time() < t_end and not hot:
        cycle_fail = 0
        for i in ids:
            d, err = bus.live(i)
            if d is None:
                fails[i][err] = fails[i].get(err, 0) + 1
                cycle_fail += 1
                continue
            p = peak[i]
            p["ma"], p["temp"] = max(p["ma"], d["ma"]), max(p["temp"], d["temp"])
            p["vmin"], p["status"] = min(p["vmin"], d["volt"]), p["status"] | d["status"]
            if d["temp"] >= MAX_TEMP_C and not hot:
                hot.append(f"id {i} reached {d['temp']} C after {seconds - (t_end - time.time()):.1f} s")
        if each_cycle:
            each_cycle()
        cycles += 1
        streak = streak + 1 if cycle_fail == len(ids) else 0
        if streak >= 3:  # nobody answered 3 cycles in a row: bus is down
            break
        time.sleep(0.02)
    lines = []
    for i in ids:
        p, f = peak[i], fails[i]
        ftxt = ", ".join(f"{k} x{v}" for k, v in f.items()) or "none"
        lines.append(f"    id {i:>2}: peak {p['ma']:6.0f} mA  max {p['temp']:>2} C  min {p['vmin']:4.1f} V  "
                     f"flags {flags(p['status']):<14} failures {ftxt}")
    total_fail = sum(sum(f.values()) for f in fails.values())
    if hot:
        lines.append(f"    !! TOO HOT: {hot[0]} -- stopped this hold (limit {MAX_TEMP_C} C)")
    ok = not hot and streak < 3 and total_fail <= max(1, cycles * len(ids) // 100)  # tolerate ~1% stray misses
    print(f"  [{label}] {cycles} cycles, {'OK' if ok else 'BUS FAILED'}")
    print("\n".join(lines))
    return ok


def main():
    global MAX_TEMP_C
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--ids", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6], help="arm ids, in torque-on order")
    ap.add_argument("--hold", type=float, default=4.0, help="seconds to watch after each torque-on")
    ap.add_argument("--with-wheels", action="store_true", help="finally stream Goal_Velocity=0 to ids 9/10")
    ap.add_argument("--wiggle", type=int, help="finally swing this motor slowly while watching the bus")
    ap.add_argument("--amp", type=int, default=300, help="wiggle amplitude in ticks (300 ~ 26 deg)")
    ap.add_argument("--max-temp", type=int, default=MAX_TEMP_C, help="abort when a motor reaches this (C)")
    args = ap.parse_args()
    MAX_TEMP_C = args.max_temp

    if args.wiggle is not None and args.wiggle not in args.ids:
        sys.exit("--wiggle id must be one of --ids (it needs torque on)")
    port = args.port or find_port()
    bus = Bus(port)
    time.sleep(1.0)  # motor_dashboard.py releases a port within 0.5 s of another process opening it
    bus.ph.ser.reset_input_buffer()
    present = [i for i in [*args.ids, 9, 10] if bus.ping(i)]
    print(f"{port}: answering ids {present}")
    missing = [i for i in args.ids if i not in present]
    if missing:
        sys.exit(f"ids {missing} don't answer even with torque off -- check wiring/power first")

    enabled = []
    culprit = None
    hold_pos = {}
    try:
        print("\nbaseline, all torque off:")
        if not poll(bus, present, args.hold, "baseline"):
            print("\n=> bus fails with NO torque on: a comms/wiring fault, not load. Check the servo cables.")
            return
        for i in args.ids:
            d, err = bus.live(i)
            if d is None:
                culprit = i
                print(f"\ncan't read id {i} before enabling it ({err})")
                break
            bus.write2(i, ADDR_GOAL, d["pos"])  # hold where it is
            hold_pos[i] = d["pos"]
            if not bus.write1(i, ADDR_TORQUE, 1):
                print(f"  (torque-on write to id {i} got no clean reply)")
            enabled.append(i)
            print(f"\ntorque ON: id {i} (holding pos {d['pos']}), torque on so far: {enabled}")
            if not poll(bus, present, args.hold, f"after id {i}"):
                culprit = i
                break
        if culprit is None and args.with_wheels:
            print("\nstreaming Goal_Velocity=0 to wheels 9/10 like teleop does:")
            t_end, wfail = time.time() + args.hold, 0
            while time.time() < t_end:
                for w in (9, 10):
                    wfail += 0 if bus.write2(w, ADDR_GOAL_VEL, 0) else 1
                for i in present:
                    bus.live(i)
                time.sleep(0.02)
            ok = poll(bus, present, 1.0, "after wheel writes")
            if wfail or not ok:
                culprit = "wheels"
                print(f"  wheel write failures: {wfail}")
        if culprit is None and args.wiggle is not None:
            import math
            w, c0, t0 = args.wiggle, hold_pos[args.wiggle], time.time()

            def swing():
                bus.write2(w, ADDR_GOAL, int(c0 + args.amp * math.sin(2 * math.pi * (time.time() - t0) / 4)))

            print(f"\nwiggling id {w} +-{args.amp} ticks around {c0} for {args.hold:g} s:")
            if not poll(bus, present, args.hold, f"wiggle id {w}", swing):
                culprit = f"wiggle {w}"
            bus.write2(w, ADDR_GOAL, c0)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        for i in reversed(enabled):
            for _ in range(5):
                if bus.write1(i, ADDR_TORQUE, 0):
                    break
                time.sleep(0.05)
            else:
                print(f"  !! couldn't switch torque off on id {i} -- power-cycle the board")
        bus.ph.closePort()

    print()
    if culprit is None:
        print(f"=> all of {enabled} held torque without the bus failing. The fault needs motion or "
              f"another bus's activity -- rerun teleop with the power log, or test longer with --hold 30.")
    elif isinstance(culprit, str) and culprit.startswith("wiggle"):
        print("=> this bus failed while one of its own motors was moving (held torque was fine).")
    elif culprit == "wheels":
        print("=> bus failed while writing wheel velocities: check wheel servos 9/10 and their cables.")
    else:
        print(f"=> bus failed right after torque-on of id {culprit}. Suspect that servo or the cable "
              f"into/out of it. Retry with --ids {culprit} alone to confirm, then swap that servo/cable.")


if __name__ == "__main__":
    main()
