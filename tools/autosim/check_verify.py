#!/usr/bin/env python3
"""Pass/fail for ./verify.sh output (used by CI): ./verify.sh > verify.txt && python3 check_verify.py verify.txt

Every run must finish, park (within 2 in.), feed only from the up CELL's half and in turret reach, end holding no
load, and count every volley right. Robot shape (RobotShape, from the CAD): the dropdown never goes up or down within
5 in. of a wall, the robot never turns more than 30 deg where its corners or dropdown could sweep into a FLOWER, and it
never comes within 0.5 in. of a FLOWER it is only passing (FLOWER size assumed: RobotShape.FLOWER_DEPTH / HALF_WIDTH).
Game rules: no part of the robot crosses the middle (G402), it ends at least 1 in. into the LOADING ZONE (PARK), and
it isn't under the HIVE with the intake on within 1 s of a TIP (G409). Prints a summary line, then each failure.
"""
import re
import sys

PARK_IN = 2.0
FLOWER_TURN_DEG = 30
FLOWER_PASS_IN = 0.5
PARK_DEPTH_IN = 1.0
TIP_CLEAR_SEC = 1.0


def main(path):
    lines = [l for l in open(path).read().splitlines() if re.match(r"^(RED|BLUE) \S+ (true|false) \S+:", l)]
    if not lines:
        print("no verify runs found in " + path)
        return 1
    bad = []
    worst_wall = 0
    worst_turn, worst_pass = 0.0, 99.0
    worst_mid, worst_park, worst_tip = -99.0, 99.0, 99.0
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
        m = re.search(r"dropdown swings near a wall=(\d+)", l)
        if m and int(m.group(1)) > 0:
            why.append("dropdown went up or down near a wall (%s loops)" % m.group(1))
        m = re.search(r"widest turn at a FLOWER (\d+) deg", l)
        if m:
            worst_turn = max(worst_turn, float(m.group(1)))
            if float(m.group(1)) > FLOWER_TURN_DEG:
                why.append("turned %s deg next to a FLOWER" % m.group(1))
        m = re.search(r"passing a FLOWER: ([-\d.]+) in", l)
        if m:
            worst_pass = min(worst_pass, float(m.group(1)))
            if float(m.group(1)) < FLOWER_PASS_IN:
                why.append("passed %s in. from a FLOWER" % m.group(1))
        m = re.search(r"past the middle ([-\d.]+) in", l)
        if m:
            worst_mid = max(worst_mid, float(m.group(1)))
            if float(m.group(1)) > 0:
                why.append("crossed the middle by %s in. (G402)" % m.group(1))
        m = re.search(r"in the LOADING ZONE at the end ([-\d.]+) in", l)
        if m:
            worst_park = min(worst_park, float(m.group(1)))
            if float(m.group(1)) < PARK_DEPTH_IN:
                why.append("only %s in. into the LOADING ZONE (PARK)" % m.group(1))
        m = re.search(r"intake on, ([\d.]+) s after a tip", l)
        if m:
            worst_tip = min(worst_tip, float(m.group(1)))
            if float(m.group(1)) < TIP_CLEAR_SEC:
                why.append("under the HIVE %s s after a TIP (G409)" % m.group(1))
        worst_wall = max([worst_wall] + [int(x) for x in re.findall(r"wall hit (\d+) in/s", l)])
        if why:
            bad.append(name + ": " + ", ".join(why))
    print("%d runs, %d failed, worst wall hit %d in/s, widest turn by a FLOWER %.0f deg, closest pass %.1f in., "
          "closest to the middle %.1f in., PARK %.1f in. into the zone, under the HIVE %.1f s after a TIP at the soonest"
          % (len(lines), len(bad), worst_wall, worst_turn, worst_pass, -worst_mid, worst_park, worst_tip))
    for b in bad:
        print("  FAIL " + b)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "verify.txt"))
