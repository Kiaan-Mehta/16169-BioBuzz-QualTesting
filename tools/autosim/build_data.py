#!/usr/bin/env python3
"""Builds the auto menu page's data.json from the simulator results and the repo's Leg / FieldPoses."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, ".build")
AUTO = os.path.join(HERE, "..", "..", "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto") + "/"
import json, re

# the robot's footprint from the CAD (RobotShape): in. from the center of the wheels
shape = open(AUTO + "RobotShape.java").read()
robot = {k.lower(): float(v) for k, v in re.findall(r"\b(FRONT|BACK|LEFT|RIGHT) = ([\d.]+)", shape)}
assert set(robot) == {"front", "back", "left", "right"}, robot

fp = open(AUTO + "FieldPoses.java").read()
poses = {}
for m in re.finditer(r"public static final Pose (\w+) = pose\(([\d.\-+ /*A-Z_]+),\s*([\d.\-]+),\s*([\d.\-]+)\)", fp):
    poses[m.group(1)] = [round(eval(m.group(2)), 3), float(m.group(3)), float(m.group(4))]
# START = pose(START_SEAM_X + RobotShape.LEFT, RobotShape.BACK, 90)
seam = float(re.search(r"START_SEAM_X = ([\d.]+)", fp).group(1))
poses["START"] = [round(seam + robot["left"], 3), robot["back"], 90.0]
# TUNED_SHOT = pose(START.x(), START.y() + n, 90)
m = re.search(r"TUNED_SHOT = pose\(START\.x\(\), START\.y\(\) \+ ([\d.]+), ([\d.\-]+)\)", fp)
if m: poses["TUNED_SHOT"] = [poses["START"][0], round(robot["back"] + float(m.group(1)), 3), float(m.group(2))]

legs = []
for m in re.finditer(r"^\s+([A-Z_]+)\((Heading\.\w+\([^)]*\)),\s*(.*?)\),?;?\s*(//.*)?$", open(AUTO + "Leg.java").read(), re.M):
    name, head, rest = m.group(1), m.group(2), m.group(3)
    pts = []
    for tok in re.findall(r"ctrl\([^)]*\)|[A-Z_]+", rest):
        if tok.startswith("ctrl"):
            a, b = re.findall(r"[\d.\-]+", tok)
            pts.append([float(a), float(b)])
        else:
            pts.append(poses[tok][:2])
    legs.append({"name": name, "heading": head.replace("Heading.", ""), "pts": pts, "travel": "_TO_" in name})

picked = json.load(open(os.path.join(BUILD, "picked.json")))
runs = json.load(open(os.path.join(BUILD, "runs.json")))
search = json.load(open(os.path.join(BUILD, "search.json")))
pick_by_set = {"+".join(sorted(p["order"])) or "none": p for p in picked}


def status(x):
    m, s, m4 = x["moving"], x["stopped"], x["mid4"]
    o = x["order"]
    if o.count("MID") > 1:
        return "second middle sweep: only finds what later tips spill"
    if not m.get("ok"):
        pairs = list(zip(o, o[1:]))
        return "no clean path between two of its pickups" if ("MID", "SF") in pairs or ("SF", "GDN") in pairs else "does not finish"
    if m["holds"] or (m4 and m4.get("holds")):
        return "a load can't reach the up CELL"
    if m["bad"]:
        return "shoots from the wrong side"
    if m.get("wallhit", 0) > 20:
        return "drives into a wall"
    p = pick_by_set.get("+".join(sorted(o)) or "none")
    if p and p["order"] == o:
        return "in the menu"
    if m["done"] > 28.5:
        return "too slow"
    return f"slower than {' > '.join(p['order'])}" if p else "not picked"


orders = []
for x in search:
    m, s = x["moving"], x["stopped"]
    orders.append({"order": x["order"], "done": m.get("done") if m.get("ok") else None,
                   "still": s.get("done") if s.get("ok") else None, "status": status(x)})
orders.sort(key=lambda o: (o["status"] != "in the menu", -len(o["order"]), o["done"] or 99))

cat = [{k: p[k] for k in ("id", "label", "where", "order", "tipsLo", "tipsHi", "shots", "done", "stillDone", "spare", "last", "park")}
       for p in picked]
json.dump({"robot": robot, "poses": poses, "legs": legs, "catalog": cat, "runs": runs, "orders": orders}, open(os.path.join(HERE, "menu", "data.json"), "w"),
          separators=(",", ":"))
print(len(legs), "legs", len(cat), "routines", len(runs), "runs", len(orders), "orders")
