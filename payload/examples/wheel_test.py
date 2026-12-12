#!/usr/bin/env python
"""Spin each base wheel (IDs 9, 10) slowly forward then back, and report travel, current and voltage.

!! WHEELS OFF THE FLOOR. On the floor the robot drives. !!
Velocity mode only (skips a wheel that isn't in mode 1). Always ends with speed 0 and torque off.
Only one program may hold the port. The wheels are on the right-arm board (bus2).

    python examples/wheel_test.py /dev/ttyACM1 [--speed 300] [--dur 2] [--ids 9 10]
"""
import argparse
import time

import scservo_sdk as scs


def enc(v):
    return (abs(v) | 0x8000) if v < 0 else v  # sign-magnitude, bit 15


def dec(v, bit=15):
    return -(v & ~(1 << bit)) if v & (1 << bit) else v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--speed", type=int, default=300, help="steps/s (4096 steps = 1 turn)")
    ap.add_argument("--dur", type=float, default=2.0)
    ap.add_argument("--ids", type=int, nargs="+", default=[9, 10])
    a = ap.parse_args()
    ph, pk = scs.PortHandler(a.port), scs.PacketHandler(0)
    if not ph.openPort():
        raise SystemExit(f"can't open {a.port}")
    ph.setBaudRate(1_000_000)

    def stop(i):
        for addr, size, val in ((46, 2, 0), (40, 1, 0)):
            for _ in range(5):
                f = pk.write2ByteTxRx if size == 2 else pk.write1ByteTxRx
                if f(ph, i, addr, val)[0] == scs.COMM_SUCCESS:
                    break

    try:
        for i in a.ids:
            mode, res, _ = pk.read1ByteTxRx(ph, i, 33)
            print(f"wheel {i}: mode {mode} (1 = velocity), read result {res}")
            if res != scs.COMM_SUCCESS or mode != 1:
                print("  not answering / not in velocity mode -- skipped")
                continue
            pk.write2ByteTxRx(ph, i, 46, 0)
            pk.write1ByteTxRx(ph, i, 40, 1)
            for v in (a.speed, -a.speed):
                pk.write2ByteTxRx(ph, i, 46, enc(v))
                t0, last, travel, fails, peak, vmin, status = time.time(), None, 0, 0, 0.0, 99.0, None
                while time.time() - t0 < a.dur:
                    d, r, _ = pk.readTxRx(ph, i, 56, 15)
                    if r != scs.COMM_SUCCESS or len(d) < 15:
                        fails += 1
                        continue
                    pos = d[0] | d[1] << 8
                    if last is not None:
                        travel += (pos - last + 2048) % 4096 - 2048
                    last = pos
                    peak = max(peak, (d[13] | d[14] << 8) * 6.5)
                    vmin = min(vmin, d[6] / 10)
                    status = d[9]
                    time.sleep(0.01)
                pk.write2ByteTxRx(ph, i, 46, 0)
                time.sleep(0.4)
                print(f"  cmd {v:+d}: travelled {travel:+d} steps ({travel / 4096 * 360:+.0f} deg), peak {peak:.0f} mA, "
                      f"min {vmin} V, read fails {fails}, status {status}")
            stop(i)
    finally:
        for i in a.ids:
            stop(i)
        ph.closePort()
        print("stopped, torque off")


if __name__ == "__main__":
    main()
