#!/usr/bin/env python3
"""Pass/fail for ./verify.sh output (used by CI): ./verify.sh > verify.txt && python3 check_verify.py verify.txt

Every run must finish, park (within 2 in.), feed only from the up CELL's half and in turret reach, end holding no
load, and count every volley right. Prints a summary line, then each failure.
"""
import re
import sys

PARK_IN = 2.0


def main(path):
    lines = [l for l in open(path).read().splitlines() if re.match(r"^(RED|BLUE) \S+ (true|false) \S+:", l)]
    if not lines:
        print("no verify runs found in " + path)
        return 1
    bad = []
    worst_wall = 0
    for l in lines:
        name = l.split(":")[0]
        why = []
        if "finished=true" not in l:
            why.append("did not finish")
        m = re.search(r"distToPark=([\d.]+)", l)
        if not m or float(m.group(1)) >= PARK_IN:
            why.append("not parked (" + (m.group(1) if m else "?") + " in.)")
        if not re.search(r"off-side-or-out-of-reach=0 ", l):
            why.append("fed off the up CELL's half or out of turret reach")
        if "holds=0" not in l:
            why.append("ended holding a load")
        if not re.search(r"volleys miscounted 0", l):
            why.append("miscounted a volley")
        if re.search(r"Exception|Error", l):
            why.append("threw an error")
        worst_wall = max([worst_wall] + [int(x) for x in re.findall(r"wall hit (\d+) in/s", l)])
        if why:
            bad.append(name + ": " + ", ".join(why))
    print("%d runs, %d failed, worst wall hit %d in/s" % (len(lines), len(bad), worst_wall))
    for b in bad:
        print("  FAIL " + b)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "verify.txt"))
