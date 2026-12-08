#!/usr/bin/env python3
"""Records every routine (RED; the page turns it round for BLUE) for the auto menu page: shooting on/off, camera
off/on (test: 1 POLLEN knocked off the alliance FLOWER, 1 loose in the middle), plus a bump test. -> runs.json"""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, ".build")
AUTO = os.path.join(HERE, "..", "..", "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto") + "/"
import json, re, subprocess
from concurrent.futures import ThreadPoolExecutor
R = re.findall(r'^    ([A-Z_]+)\("', open(AUTO + "Routine.java").read(), re.M)
R = [r for r in R if r != 'PATH_TEST']
BUMP = "%s,12,-12,35"   # shoved 17 in. and turned 35 deg, mid-auto


def one(job):
    rid, moving, cam, bump = job
    out = os.path.join(BUILD, f"rec_{rid}_{moving}_{cam}_{bump is not None}.json")
    props = [f"-Drecord={out}"] + ([f"-Dbump={bump}"] if bump else [])
    subprocess.run(["java", *props, "-cp", "out", "FastSim", "RED", rid, "true" if moving else "false", "34", "-"] + (["camera"] if cam else []),
                   cwd=BUILD, capture_output=True)
    d = json.load(open(out))
    return (f"{rid}|{'m' if moving else 's'}|{'c' if cam else 'n'}|{'b' if bump else '-'}", d)


picked = {p["id"]: p for p in json.load(open(os.path.join(BUILD, "picked.json")))}
jobs = [(r, m, c, None) for r in R for m in (True, False) for c in (False, True)]
with ThreadPoolExecutor(4) as ex:
    runs = dict(ex.map(one, jobs))


def bump_for(r):
    """A shove partway through: 17 in. and 35 deg, in whichever diagonal keeps the robot on the field."""
    t = round(min(picked[r]["done"] * 0.45, 12), 1)
    f = min(runs[f"{r}|m|n|-"]["frames"], key=lambda q: abs(q[0] - t))
    for dx, dy in ((12, -12), (12, 12), (-12, 12), (-12, -12)):
        x, y = f[1] + dx, f[2] + dy
        if 14 < x < 66 and 14 < y < 130 and not (34 < x < 61 and 38 < y < 104):
            return f"{t},{dx},{dy},35"
    return f"{t},12,0,35"


with ThreadPoolExecutor(4) as ex:
    runs.update(dict(ex.map(one, [(r, True, False, bump_for(r)) for r in R])))
json.dump(runs, open(os.path.join(BUILD, "runs.json"), "w"), separators=(",", ":"))
print(len(runs), "runs", sum(len(json.dumps(v)) for v in runs.values()) // 1024, "KB")
