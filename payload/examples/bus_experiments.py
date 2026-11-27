#!/usr/bin/env python
"""Automated motor/motion experiments on one Feetech bus: which servo, motion or current breaks it.

Each trial: health check -> torque on the trial's servos (holding where they are) -> optional
Torque_Limit on the movers -> move the movers toward mid-range and back (sine) or ramp out and
hold, polling every servo the whole time -> recovery watch -> glide back -> torque off -> idle
watch. If the bus stays dead it beeps and asks for a power cycle, waits until every servo answers
again, records that, and carries on.

Trial spec (repeat -t), space-separated key=value:
    move=2            servo(s) to move (comma list)
    torque=same|all|1,2,3   servos torqued during the trial (default: same as move)
    mode=sine|hold    sine: out and back every `period` s; hold: ramp out in 1.5 s, then hold
    amp=300 period=4 dur=5 limit=1000 (Torque_Limit for movers, 0-1000) reps=1

Presets (--preset, repeatable): control (all torqued, move 2), single (each arm id alone),
all (all torqued, move each id).

    python examples/bus_experiments.py --preset control --preset single
    python examples/bus_experiments.py -t "move=2 limit=250" -t "move=2 mode=hold" --reps 2

Saved in debug_logs/<time>_bus_experiments/: trials.csv (one row per trial), events.csv (every bus
transaction, phase = trial name), info.json, console.txt, meta.json, kernel.log.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import time
from collections import Counter

import bus_torque_bisect as bt

ADDR_TORQUE_LIMIT = 48
FAIL_RUN = 10  # this many all-failed cycles in a row = bus down, stop moving


def parse_spec(text, arm):
    kv = dict(tok.split("=", 1) for tok in text.split())
    ids = lambda s: [int(x) for x in s.split(",")]  # noqa: E731
    movers = ids(kv["move"])
    tq = kv.get("torque", "same")
    torqued = movers if tq == "same" else (list(arm) if tq == "all" else ids(tq))
    spec = {"movers": movers, "torqued": sorted(set(torqued) | set(movers)), "mode": kv.get("mode", "sine"),
            "amp": int(kv.get("amp", 300)), "period": float(kv.get("period", 4)),
            "dur": float(kv.get("dur", 5)), "limit": int(kv["limit"]) if "limit" in kv else None,
            "reps": int(kv.get("reps", 1))}
    tqname = "alone" if spec["torqued"] == sorted(movers) else (
        "all torqued" if spec["torqued"] == sorted(arm) else f"torqued {spec['torqued']}")
    extra = [spec["mode"]] if spec["mode"] != "sine" else []
    extra += [f"limit {spec['limit']}"] if spec["limit"] is not None else []
    extra += [f"amp {spec['amp']}"] if spec["amp"] != 300 else []
    extra += [f"period {spec['period']:g}"] if spec["period"] != 4 else []
    spec["name"] = f"move {','.join(map(str, movers))} {tqname}" + (f" ({', '.join(extra)})" if extra else "")
    return spec


def presets(name, arm):
    if name == "control":
        return ["move=2 torque=all"]
    if name == "single":
        return [f"move={i}" for i in arm]
    if name == "all":
        return [f"move={i} torque=all" for i in arm]
    sys.exit(f"unknown preset {name}")


def alert(msg):
    """Reach the person at the robot even if nobody watches this terminal: desktop popup + voice."""
    for cmd in (["notify-send", "-u", "critical", "XLeRobot bus test", msg],
                ["paplay", "/usr/share/sounds/freedesktop/stereo/alarm-clock-elapsed.oga"],
                ["spd-say", "-w", msg]):
        try:
            subprocess.run(cmd, timeout=15, capture_output=True)
        except Exception:
            pass


def wait_all_back(bus, ids, window):
    t0, back = time.time(), {}
    while time.time() - t0 < window and len(back) < len(ids):
        for i in ids:
            if i not in back and bus.ping(i):
                back[i] = round(time.time() - t0, 3)
        time.sleep(0.02)
    return back


def recover(bus, ids, torqued):
    """After a failure: how long until everyone answers, did torque survive (= power kept)?"""
    bus.log.phase += " / recovery"
    back = wait_all_back(bus, ids, 10.0)
    out = {"back_s": {i: back.get(i) for i in ids}, "power_cycle": False, "dead_s": None}
    if len(back) < len(ids):
        silent = [i for i in ids if i not in back]
        print(f"\a\n  !! BUS DEAD ({silent} silent 10 s). Power-cycle the right-arm board now "
              f"(unplug its 12 V, wait 3 s, plug back). Waiting for the servos ...\a", flush=True)
        alert("Right arm bus is dead. Please power cycle the right arm board.")
        t0, t_nag = time.time(), time.time()
        while True:
            if len(wait_all_back(bus, ids, 0.5)) == len(ids):
                break
            if time.time() - t_nag > 30:
                print(f"  ... still dead after {time.time() - t0:.0f} s -- power-cycle the board\a", flush=True)
                alert("Still dead. Power cycle the right arm board again.")
                t_nag = time.time()
            if time.time() - t0 > 900:
                sys.exit("gave up after 15 min")
        out.update(power_cycle=True, dead_s=round(time.time() - t0, 1))
        print(f"  servos back after {out['dead_s']:g} s", flush=True)
        alert("Servos are back. Continuing.")
    tq = {}
    for i in torqued:
        d = bus.read(i, bt.ADDR_TORQUE, 1)
        tq[i] = d[0] if d else None
    out["torque_lost"] = [i for i in torqued if tq.get(i) == 0]
    out["torque_unknown"] = [i for i in torqued if tq.get(i) is None]
    volts = {}
    for i in ids:
        v, _, _ = bus.live(i)
        volts[i] = v["volt"] if v else None
    out["volt_after"] = volts
    return out


def release(bus, torqued, movers, start, limits):
    """Glide movers back to where the trial started, restore Torque_Limit, torque off."""
    cur = {}
    for m in movers:
        v, _, _ = bus.live(m)
        cur[m] = v["pos"] if v else None
    t0 = time.time()
    while time.time() - t0 < 1.5:
        f = (time.time() - t0) / 1.5
        for m in movers:
            if cur[m] is not None:
                bus.write(m, bt.ADDR_GOAL, int(cur[m] + (start[m] - cur[m]) * f), 2)
        time.sleep(0.02)
    for m in movers:
        bus.write(m, bt.ADDR_GOAL, start[m], 2)
    time.sleep(0.4)
    for i in torqued:
        if i in limits:
            bus.write(i, ADDR_TORQUE_LIMIT, limits[i], 2)
        for _ in range(5):
            if bus.write(i, bt.ADDR_TORQUE, 0, 1):
                break
            time.sleep(0.05)


def idle_watch(bus, ids, seconds, label):
    bus.log.phase = label
    t0, fails = time.time(), Counter()
    while time.time() - t0 < seconds:
        for i in ids:
            v, res, _ = bus.live(i)
            if v is None:
                fails[res] += 1
        time.sleep(0.01)
    return fails


def run_trial(bus, ids, spec, info):
    name, torqued, movers = spec["name"], spec["torqued"], spec["movers"]
    bus.log.phase = name
    start, base_v = {}, {}
    for i in ids:
        v, res, _ = bus.live(i)
        if v is None and i in torqued:
            return {"result": "PRE-FAIL", "pre_fail": f"id {i} {res}"}
        if v:
            start[i], base_v[i] = v["pos"], v["volt"]
    limits = {}
    for i in torqued:
        bus.write(i, bt.ADDR_GOAL, start[i], 2)
        if spec["limit"] is not None and i in movers:
            limits[i] = (info.get(i) or {}).get("torque_limit", 1000)
            bus.write(i, ADDR_TORQUE_LIMIT, spec["limit"], 2)
        bus.write(i, bt.ADDR_TORQUE, 1, 1)
    sign = {m: (1 if start[m] < bt.MID else -1) for m in movers}
    st = {i: {"fails": Counter(), "vmin": 99.0, "glitch": 0} for i in ids}
    last, prev = {}, {}
    peak = {m: {"ma": 0.0, "load": 0.0, "err": 0} for m in movers}
    follow = {m: 0 for m in movers}
    first, streak, cycles, uart, err_bits = None, 0, 0, Counter(), 0
    goals = {}
    t0 = time.time()
    while time.time() - t0 < spec["dur"]:
        t = time.time() - t0
        if spec["mode"] == "hold":
            k = spec["amp"] * min(1.0, t / 1.5)
        else:
            k = spec["amp"] * (1 - math.cos(2 * math.pi * t / spec["period"])) / 2
        goals = {m: int(start[m] + sign[m] * k) for m in movers}
        for m, g in goals.items():
            bus.write(m, bt.ADDR_GOAL, g, 2)
        failed_now = 0
        for i in ids:
            v, res, _ = bus.live(i)
            s = st[i]
            if v is None:
                s["fails"][res] += 1
                failed_now += 1
                if first is None:
                    first = {"t": round(t, 3), "id": i, "res": res,
                             "movers": {m: ({"pos": last[m]["pos"], "goal": goals[m], "ma": last[m]["ma"],
                                             "load": last[m]["load_pct"]} if m in last else None) for m in movers}}
                continue
            p = last.get(i)
            prev[i], last[i] = p, v
            err_bits |= (v["err"] or 0) | v["status"]
            if p:
                if abs(v["temp"] - p["temp"]) > 4 or abs(v["volt"] - p["volt"]) > 0.4:
                    s["glitch"] += 1
                s["vmin"] = min(s["vmin"], max(v["volt"], p["volt"]))
            if i in peak:
                peak[i]["ma"] = max(peak[i]["ma"], v["ma"])
                peak[i]["load"] = max(peak[i]["load"], abs(v["load_pct"]))
                follow[i] = max(follow[i], abs(v["pos"] - goals[i]))
        uart.update(bus.uart_delta())
        cycles += 1
        streak = streak + 1 if failed_now == len(ids) else 0
        if streak >= FAIL_RUN:
            break
        time.sleep(0.005)
    run_s = time.time() - t0
    total = Counter()
    for s in st.values():
        total.update(s["fails"])
    nfail = sum(total.values())
    down = streak >= FAIL_RUN
    result = "FAILED" if down or nfail >= 4 else ("glitchy" if nfail else "clean")
    rec = recover(bus, ids, torqued) if nfail else {}
    bus.log.phase = name + " / release"
    release(bus, torqued, movers, start, limits)
    bus.log.row(op="trial", result=result)
    return {"result": result, "cycles": cycles, "run_s": round(run_s, 2), "failed_reads": nfail,
            "by_class": dict(total), "fails_by_id": {i: sum(s["fails"].values()) for i, s in st.items()},
            "first": first, "peak": peak, "follow_max": follow,
            "vdrop": {i: round(base_v.get(i, 0) - st[i]["vmin"], 1) for i in ids if st[i]["vmin"] < 99},
            "glitches": {i: st[i]["glitch"] for i in ids if st[i]["glitch"]}, "uart": dict(uart),
            "err_bits": bt.bits(err_bits, bt.ERRBITS), "bus_down": down, **rec}


def summary_line(n, total, spec, r):
    head = f"[{n}/{total}] {spec['name']:<38} {r['result']:<8}"
    if r["result"] == "PRE-FAIL":
        return head + f" {r['pre_fail']}"
    mv = "; ".join(f"id{m} peak {p['ma']:.0f} mA {p['load']:.0f}% lag {r['follow_max'][m]}" for m, p in r["peak"].items())
    out = [head + f" {r['cycles']} cyc, {mv}"]
    if r["failed_reads"]:
        f = r["first"]
        fm = "; ".join(f"id{m} {d['pos']}->{d['goal']} {d['ma']:.0f}mA {d['load']:+.0f}%" if d else f"id{m} ?"
                       for m, d in f["movers"].items())
        by_id = " ".join(f"{i}:{c}" for i, c in r["fails_by_id"].items() if c)
        out.append(f"      first fail {f['t']:.2f} s id{f['id']} {f['res']} (movers then: {fm}); "
                   f"{r['failed_reads']} failed reads {r['by_class']} by id {by_id}")
        back = {i: s for i, s in r["back_s"].items() if s is None or s > 0.1}
        out.append(f"      recovery: {'POWER CYCLE needed, dead ' + str(r['dead_s']) + ' s' if r['power_cycle'] else 'self'}"
                   f"{'; slow ids ' + str(back) if back else ''}; torque lost on {r['torque_lost'] or 'none'}"
                   f"{'; unknown ' + str(r['torque_unknown']) if r['torque_unknown'] else ''}")
    drops = {i: d for i, d in r["vdrop"].items() if d >= 0.3}
    extras = []
    if drops:
        extras.append(f"V drop {drops}")
    if r["uart"]:
        extras.append(f"uart {r['uart']}")
    if r["err_bits"] != "-":
        extras.append(f"servo flags {r['err_bits']}")
    if extras:
        out.append("      " + "; ".join(extras))
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--arm", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6])
    ap.add_argument("-t", "--trial", action="append", default=[], help="trial spec, see top")
    ap.add_argument("--preset", action="append", default=[], help="control | single | all")
    ap.add_argument("--reps", type=int, default=1, help="repeat the whole list")
    ap.add_argument("--idle", type=float, default=2.0, help="idle watch between trials (s)")
    ap.add_argument("--note", default="")
    args = ap.parse_args()

    from lerobot.robots.xlerobot.debug_logs import start_session

    session = start_session(note=args.note)
    texts = [t for p in args.preset for t in presets(p, args.arm)] + args.trial
    if not texts:
        sys.exit("no trials: give --preset and/or -t")
    specs = []
    for _ in range(args.reps):
        for text in texts:
            s = parse_spec(text, args.arm)
            specs += [s] * s["reps"]
    print(f"{time.strftime('%Y-%m-%d %H:%M:%S')}  {' '.join(sys.argv[1:])}  ({len(specs)} trials)")
    log = bt.EventLog(session.file("events.csv"))
    t_start = time.time()
    port = args.port or bt.find_port(log)
    bus = bt.open_bus(port, log)
    log.phase = "scan"
    ids = [i for i in dict.fromkeys([*args.arm, 9, 10]) if any(bus.ping(i) for _ in range(3))]
    missing = [i for i in args.arm if i not in ids]
    print(f"{port} ({bt.by_id(port)}): answering {ids}")
    if missing:
        recover(bus, [*args.arm], [])
        ids = [i for i in dict.fromkeys([*args.arm, 9, 10]) if any(bus.ping(i) for _ in range(3))]
    info = bt.read_info(bus, ids)
    session.file("info.json").write_text(json.dumps(info, indent=1))

    rows, counts = [], Counter()
    fcsv = open(session.file("trials.csv"), "w", newline="")
    w = csv.writer(fcsv)
    cols = ["n", "time", "trial", "movers", "torqued", "mode", "amp", "period", "limit", "result", "run_s", "cycles",
            "failed_reads", "by_class", "fails_by_id", "first_fail_t", "first_fail_id", "first_fail_class",
            "movers_at_first_fail", "peak", "follow_max", "vdrop", "glitches", "uart", "err_bits", "bus_down",
            "power_cycle", "dead_s", "back_s", "torque_lost", "volt_after", "idle_fails_after"]
    w.writerow(cols)
    try:
        for n, spec in enumerate(specs, 1):
            r = run_trial(bus, ids, spec, info)
            idle = idle_watch(bus, ids, args.idle, f"idle after {n}")
            r["idle_fails_after"] = dict(idle)
            print(summary_line(n, len(specs), spec, r) + (f"\n      idle after: {dict(idle)}" if idle else ""),
                  flush=True)
            counts[(spec["name"], r["result"])] += 1
            f = r.get("first") or {}
            w.writerow([n, time.strftime("%H:%M:%S"), spec["name"], spec["movers"], spec["torqued"], spec["mode"],
                        spec["amp"], spec["period"], spec["limit"], r["result"], r.get("run_s"), r.get("cycles"),
                        r.get("failed_reads"), json.dumps(r.get("by_class")), json.dumps(r.get("fails_by_id")),
                        f.get("t"), f.get("id"), f.get("res"), json.dumps(f.get("movers")), json.dumps(r.get("peak")),
                        json.dumps(r.get("follow_max")), json.dumps(r.get("vdrop")), json.dumps(r.get("glitches")),
                        json.dumps(r.get("uart")), r.get("err_bits"), r.get("bus_down"), r.get("power_cycle"),
                        r.get("dead_s"), json.dumps(r.get("back_s")), json.dumps(r.get("torque_lost")),
                        json.dumps(r.get("volt_after")), json.dumps(r["idle_fails_after"])])
            fcsv.flush()
            rows.append((spec, r))
    except KeyboardInterrupt:
        print("\ninterrupted -- releasing torque")
        session.outcome = "interrupted"
        log.phase = "interrupt release"
        for i in args.arm:
            bus.write(i, bt.ADDR_TORQUE, 0, 1)
    finally:
        fcsv.close()
        bus.close()
        log.close()
        kl = bt.kernel_log(t_start, session.file("kernel.log"))
        print("\nkernel USB/serial messages: " + ("none" if not kl else "\n  " + "\n  ".join(kl)))
    print("\nper trial type:")
    names = list(dict.fromkeys(s["name"] for s, _ in rows))
    for nm in names:
        c = {res: counts[(nm, res)] for res in ("FAILED", "glitchy", "clean", "PRE-FAIL") if counts[(nm, res)]}
        print(f"  {nm:<40} {c}")
    if session.outcome == "ok":
        session.outcome = "; ".join(
            f"{nm}: " + ",".join(f"{res} x{counts[(nm, res)]}" for res in ("FAILED", "glitchy", "clean", "PRE-FAIL")
                                 if counts[(nm, res)]) for nm in names)[:500]


if __name__ == "__main__":
    main()
