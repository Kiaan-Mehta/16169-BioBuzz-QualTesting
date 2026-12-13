#!/usr/bin/env python3
"""Every order of the pickups, run in the fast simulator (the real auto code): keep the good ones.

Writes search.json: per order, both shooting modes, plus runs with 4 loose POLLEN in the middle (camera on), both modes.
"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, ".build")
AUTO = os.path.join(HERE, "..", "..", "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto") + "/"
import itertools, json, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

KEYS = ["AF", "SF", "MID", "GDN"]
orders = []
for n in range(0, 5):
    for sub in itertools.combinations(KEYS, n):
        for perm in itertools.permutations(sub):
            orders.append(list(perm))
# a second sweep of the middle at the end (it can find POLLEN spilled by the tips the auto just made)
for o in list(orders):
    if o and o[-1] != "MID" and o.count("MID") <= 1 and o + ["MID"] not in orders:
        orders.append(o + ["MID"])


def run(order, moving, extra=(), props=()):
    cmd = ["java", *props, "-cp", "out", "FastSim", "RED", "ORDER:" + ",".join(order), "true" if moving else "false", "34", "x", *extra]
    out = subprocess.run(cmd, capture_output=True, text=True, cwd=BUILD).stdout
    r = {"ok": "finished=true" in out}
    m = re.search(r"finished=\w+ at ([\d.]+)s\s+volleys=(\d+).*distToPark=([\d.]+)", out)
    if not m:
        return {"ok": False, "err": out[-300:]}
    r.update(done=float(m.group(1)), volleys=int(m.group(2)), park=float(m.group(3)))
    r["bad"] = int(re.search(r"off-side-or-out-of-reach=(\d+)", out).group(1))
    h = re.search(r"hive: (\w+) CELL \((\w+)\) up, (\d+) in it, (\d+) tips?[^|]*\|.*?holds=(\d+)", out)
    r.update(up=h.group(1), count=int(h.group(3)), tips=int(h.group(4)), holds=int(h.group(5)))
    r["wallhit"] = float(re.search(r"wall hit ([\d.]+)", out).group(1))
    mid = re.search(r"past the middle ([-\d.]+) in", out)  # > 0 = crossed it (G402), as check_verify.py judges
    r["middle"] = float(mid.group(1)) if mid else None
    r["timeline"] = [l for l in out.splitlines() if re.match(r"\s*\d+\.\d+s\s", l)]
    return r


def job(o):
    return {"order": o, "moving": run(o, True), "stopped": run(o, False),
            "mid4": run(o, True, ("camera", "mid4")) if "MID" in o else None,
            "mid4s": run(o, False, ("camera", "mid4")) if "MID" in o else None}


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=int(sys.argv[1]) if len(sys.argv) > 1 else 4) as ex:
        res = list(ex.map(job, orders))
    json.dump(res, open(os.path.join(BUILD, "search.json"), "w"))
    print(len(res), "orders")
