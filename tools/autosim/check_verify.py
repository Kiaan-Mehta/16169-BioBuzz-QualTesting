#!/usr/bin/env python3
"""Pass/fail for ./verify.sh output (used by CI): ./verify.sh > verify.txt && python3 check_verify.py verify.txt

Every run must finish, park (within 2 in.), feed only from the up CELL's half and in turret reach, end AUTO (30 s)
with no POLLEN on board, and count every volley right, fed with the team's ball count set to that count and the
team's shot boost started. Holding a volley for a while because the up CELL is out of
reach (the HIVE didn't tip as planned) is right, not a failure: the summary counts those runs. Robot shape (RobotShape, from the CAD): the dropdown never goes up or down within
5 in. of a wall, the robot never turns more than 30 deg where its corners or dropdown could sweep into a FLOWER, and it
never comes within 0.5 in. of a FLOWER it is only passing (FLOWER size assumed: RobotShape.FLOWER_DEPTH / HALF_WIDTH).
Game rules: no part of the robot crosses the middle (G402), it ends at least 1 in. into the LOADING ZONE (PARK), and
it isn't under the HIVE with the intake on within 1 s of a TIP (G409). Tuned-spot volleys (AutoBlocks.SPOT_EXACT)
feed only from 36 +/- 0.5 in. (turret pivot to the up CELL) unless they gave up on the spot, and both tuned spots are
36 in. from their CELLs by FieldPoses. Also: it is at least 1 in. into the LOADING
ZONE when AUTO ends, 30 s after START (the start delay counts), never has a 5th POLLEN offered to a running intake
with 4 on board (G407), and never skips a volley while it really holds POLLEN.

./sweep.sh runs tag each line's 4th word camera/CONFIG (see sweep.sh). A shooter fault (nospin, turretstuck) can't
score, so holding a load and the volley counts aren't checked; Paths only with a pause runs past 30 s by design
(the Driver Station timer is off), so PARK is judged where it ends. Prints a summary line, then each failure.
"""
import re
import sys

PARK_IN = 2.0
FLOWER_TURN_DEG = 30
FLOWER_PASS_IN = 0.5
PARK_DEPTH_IN = 1.0
TIP_CLEAR_SEC = 1.0
SPOT_TOL_IN = 0.51  # AutoBlocks.SPOT_SHOT_TOL_IN 0.5 (+ the sim's rounding)


def main(path):
    lines = [l for l in open(path).read().splitlines() if re.match(r"^(RED|BLUE) \S+ (true|false) \S+:", l)]
    if not lines:
        print("no verify runs found in " + path)
        return 1
    bad = []
    worst_wall = 0
    worst_turn, worst_pass = 0.0, 99.0
    worst_mid, worst_park, worst_tip, worst_park30 = -99.0, 99.0, 99.0, 99.0
    held = 0
    worst_spot, gave_up = 0.0, 0
    for l in lines:
        name = l.split(":")[0]
        config = name.split()[3].split("/", 1)[1] if "/" in name.split()[3] else ""
        no_shooter = any(f in config for f in ("nospin", "turretstuck"))
        # SHOOTING OFF is a test mode: it keeps every POLLEN it picks up (nothing is fed), so a second full pickup
        # always meets a full robot; holding, the counts and G407 mean nothing there
        test_mode = "shootoff" in config
        untimed = "pause" in config
        why = []
        if "finished=true" not in l:
            why.append("did not finish")
        m = re.search(r"distToPark=([\d.]+)", l)
        if not m or float(m.group(1)) >= PARK_IN:
            why.append("not parked (" + (m.group(1) if m else "?") + " in.)")
        if not re.search(r"off-side-or-out-of-reach=0 ", l):
            why.append("fed off the up CELL's half or out of turret reach")
        if "holds=0" not in l:
            held += 1
        m = re.search(r"POLLEN on board at 30 s=(\d+), at the end=(\d+)", l)
        if not m:
            why.append("no end-of-AUTO POLLEN count")
        elif max(int(m.group(1)), int(m.group(2))) > 0 and not no_shooter and not test_mode:
            why.append("ended holding a load (%s on board at 30 s, %s at the end)" % (m.group(1), m.group(2)))
        if not re.search(r"volleys miscounted 0", l) and not no_shooter and not test_mode:
            why.append("miscounted a volley")
        # every feed starts the team's shot boost
        m, f = re.search(r"shot boosts=(\d+)", l), re.search(r"volleys=(\d+)", l)
        if m and f and int(m.group(1)) != int(f.group(1)) and not test_mode and "paths" not in config:
            why.append("%s feeds but %s shot boosts" % (f.group(1), m.group(1)))
        if re.search(r"skipped \(robot really held [1-9]", l):
            why.append("skipped a volley holding POLLEN")
        m = re.search(r"G407 offered a 5th=(\d+)", l)
        if m and int(m.group(1)) > 0 and not test_mode:
            why.append("4 on board with the intake on and a 5th POLLEN there (G407, %s loops)" % m.group(1))
        m = re.search(r"at 30 s ([-\d.]+) in", l)
        if m and not untimed:
            worst_park30 = min(worst_park30, float(m.group(1)))
            if float(m.group(1)) < PARK_DEPTH_IN:
                why.append("only %s in. into the LOADING ZONE when AUTO ends (PARK)" % m.group(1))
        # tuned-spot volleys (AutoBlocks.SPOT_EXACT): fed only with the turret pivot TUNED_SHOT_DISTANCE_IN (36) +/-
        # SPOT_SHOT_TOL_IN from the up CELL, unless it gave up (blocked); the spots themselves exactly 36 by FieldPoses
        m = re.search(r"\(TUNED_SHOT_DISTANCE_IN ([\d.]+)\)", l)
        SPOT_IN = float(m.group(1)) if m else 36.0  # FieldPoses.TUNED_SHOT_DISTANCE_IN, as the sim prints it
        for a, b in re.findall(r"([\d.]+)-([\d.]+) in \(tuned spot\)", l):
            worst_spot = max(worst_spot, abs(float(a) - SPOT_IN), abs(float(b) - SPOT_IN))
            if abs(float(a) - SPOT_IN) > SPOT_TOL_IN or abs(float(b) - SPOT_IN) > SPOT_TOL_IN:
                why.append("a tuned-spot volley fed from %s-%s in., not %.0f +/- %.1f" % (a, b, SPOT_IN, SPOT_TOL_IN))
        gave_up += len(re.findall(r"\(tuned spot, gave up\)", l))
        m = re.search(r"tuned spots by geometry: near ([\d.]+) in, far ([\d.]+) in", l)
        if m and (abs(float(m.group(1)) - SPOT_IN) > 0.01 or abs(float(m.group(2)) - SPOT_IN) > 0.01):
            why.append("tuned spots %s / %s in. from their CELLs, not %.0f" % (m.group(1), m.group(2), SPOT_IN))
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
          "closest to the middle %.1f in., PARK %.1f in. into the zone (%.1f in. at 30 s), under the HIVE %.1f s after a TIP at the soonest, "
          "held a volley (up CELL out of reach) in %d, tuned-spot volleys within %.2f in. of 36 (gave up on the spot %d times)"
          % (len(lines), len(bad), worst_wall, worst_turn, worst_pass, -worst_mid, worst_park, worst_park30, worst_tip, held,
             worst_spot, gave_up))
    for b in bad:
        print("  FAIL " + b)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "verify.txt"))
