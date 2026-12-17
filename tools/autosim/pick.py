#!/usr/bin/env python3
"""From search.json: the fastest good order per set of pickups, its time checks, names; writes picked.json."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, ".build")
AUTO = os.path.join(HERE, "..", "..", "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto") + "/"
import json, math, re
from collections import defaultdict

res = json.load(open(os.path.join(BUILD, "search.json")))
TIP_AT = 8  # HiveSide.TIP_AT: POLLEN per tip (the 3 staged NECTAR count as 4)
MARGIN = 1.5                 # finish this far before 30 s (HogRider: 0.5)
HOG = ["AF", "SF"]   # HogRider (team, 2026-12-12: no middle sweep; 2026-12-17: no GARDEN, shoot the far FLOWER's load and park)
NAME = {"START": "START", "AF": "ALLIANCE_FLOWER", "SF": "SCORING_FLOWER", "MID": "MIDDLE", "GDN": "GARDEN", "PARK": "PARK"}
LABEL = {"AF": "alliance FLOWER", "SF": "far FLOWER", "MID": "middle", "GDN": "GARDEN"}


WALL_HIT = 20                # in/s: hitting a wall harder than this rules an order out (the GARDEN corner is ~18)


def ok(r, lim):
    return bool(r) and r.get("ok") and r["bad"] == 0 and r["holds"] == 0 and r["park"] < 2 and r["done"] <= lim \
        and r.get("wallhit", 0) <= WALL_HIT and (r.get("middle") is None or r["middle"] <= 0)  # G402, as CI checks


def half_down(v):
    return math.floor(v * 2) / 2


def half_up(v):
    return math.ceil(v * 2) / 2


def t_of(timeline, label):
    for l in timeline:
        m = re.match(r"\s*([\d.]+)s\s+(\S+)", l)
        if m and m.group(2) == label:
            return float(m.group(1))
    return None


# steps that come before a leg in the same piece (stop-then-shoot: the volley is shot before the leg starts)
BEFORE_LEG = ("face HIVE", "shoot ", "hold: ", "skip volley", "empty: no volley")


def start_of(timeline, leg):
    """When the piece that drives this leg starts: the leg, or the standing volley just before it."""
    rows = [re.match(r"\s*([\d.]+)s\s+(.*?)\s+\(", l) for l in timeline]
    rows = [(float(m.group(1)), m.group(2)) for m in rows if m]
    i = next((k for k, (_, lab) in enumerate(rows) if lab.split()[0] == leg), None)
    if i is None:
        return None
    while i > 0 and rows[i - 1][1].startswith(BEFORE_LEG):
        i -= 1
    return rows[i][0]


def guards(order, *runs):
    """{last, park} seconds the time checks need: from where that piece starts (its standing volley, if any) to the
    end, plus 1 s; the most over these runs."""
    prev = order[-2] if len(order) > 1 else "START"
    g = {"last": None, "park": None}
    for r in runs:
        if not r or not r.get("ok"):
            continue
        tl = r["timeline"]
        last = start_of(tl, NAME[prev] + "_TO_" + NAME[order[-1]]) if order else None
        # (the end may go by the tuned shot first: AutoBlocks.TUNED_LAST_SHOT)
        end = NAME[order[-1] if order else "START"]
        park = start_of(tl, end + "_TO_TUNED_SHOT")
        if park is None: park = start_of(tl, end + "_TO_PARK")
        if last is not None and len(order) > 1:
            g["last"] = max(g["last"] or 0, half_up(r["done"] - last + 1.0))
        if park is not None:
            g["park"] = max(g["park"] or 0, half_up(r["done"] - park + 1.0))
    return g


def rest(order, *runs):
    """Per pickup: seconds from when it's done (the next piece starts) to the end, plus 1 s; the most over these runs."""
    out = []
    for i, p in enumerate(order):
        leg = NAME[p] + "_TO_" + NAME[order[i + 1] if i + 1 < len(order) else "PARK"]
        alt = NAME[p] + "_TO_TUNED_SHOT" if i + 1 == len(order) else leg
        v = [x["done"] - t for x in runs if x and x.get("ok")
             for t in [start_of(x["timeline"], alt) if start_of(x["timeline"], alt) is not None else start_of(x["timeline"], leg)] if t is not None]
        out.append(half_up(max(v) + 1.0) if v else 30)
    return out


def shots(r):
    out = []
    tl = r["timeline"]
    for i, l in enumerate(tl):
        m = re.search(r"shoot (\d+) into the (near|far) CELL.*raised=(\w+)", l)
        if not m:
            continue
        nxt = next((re.search(r"raised=(\w+)", x).group(1) for x in tl[i + 1:] if "raised=" in x), m.group(3))
        out.append(m.group(2) + (" (tip)" if nxt != m.group(3) else ""))
    return out


def tips_text(lo, hi):
    f = lambda x: str(int(x)) if x == int(x) else str(x)
    t = f(lo) if hi <= lo else f(lo) + "-" + f(hi)
    return t + (" tip" if hi == 1 and lo == 1 else " tips")


by = defaultdict(list)
for x in res:
    o = x["order"]
    if o.count("MID") > 1:
        continue  # a second middle sweep only finds what later tips spill: not worth its time
    lim = 30 - (0.5 if o == HOG else MARGIN)
    # both shooting modes, as CI checks both (stop-to-shoot is the match default)
    if not ok(x["moving"], lim) or not ok(x["stopped"], 30) or (x["mid4"] is not None and not ok(x["mid4"], 29.5)):
        continue
    by["+".join(sorted(o)) or "none"].append(x)

picked = []
for key, xs in by.items():
    xs.sort(key=lambda x: (x["moving"]["done"], x["stopped"].get("done", 99)))
    hog = next((x for x in xs if x["order"] == HOG), None)
    best = hog or xs[0]
    m, s, m4, s4 = best["moving"], best["stopped"], best["mid4"], best.get("mid4s")
    lo = m["tips"] + half_down(m["count"] / TIP_AT)
    hi = max(lo, (m4["tips"] + half_down(m4["count"] / TIP_AT)) if m4 else lo)
    o = best["order"]
    pid = "HOG_RIDER" if o == HOG else ("_".join(o) + ("_ONLY" if len(o) == 1 else "")) if o else "PRELOAD_PARK"
    code = " > ".join(o) if o else "preload, park"
    # time checks and the rest of the plan after each pickup: the plain run or 4 POLLEN in the middle (a standing
    # volley after it, stop-then-shoot), whichever is longer
    gm, gs = guards(o, m, m4), guards(o, s, s4) if s.get("ok") else {"last": None, "park": None}
    # stop-then-shoot, last check when the intake current says the robot is empty (no standing volley first)
    ge = guards(o, s) if s.get("ok") else {"last": None}
    rm = rest(o, m, m4)
    rs = rest(o, s, s4) if s.get("ok") else rm
    picked.append({
        "id": pid, "order": o, "tipsLo": lo, "tipsHi": hi,
        "label": f"{tips_text(lo, hi)}: {code}" + (" (HogRider)" if o == HOG else ""),
        "where": ", ".join(LABEL[p] for p in o) if o else "no pickups",
        "shots": shots(m), "done": m["done"], "stillDone": s.get("done") if s.get("ok") else None,
        "spare": [max(0, half_down(30 - m["done"] - 1)), max(0, half_down(30 - s["done"] - 1)) if s.get("ok") else 0],
        "rest": [rm, rs],
        "last": [gm["last"], gs["last"] if gs["last"] is not None else gm["last"]]
                + ([ge["last"]] if ge["last"] is not None and gs["last"] is not None and ge["last"] < gs["last"] else []),
        "park": [gm["park"], gs["park"] if gs["park"] is not None else gm["park"]],
        "faster": [f"{'>'.join(x['order'])} {x['moving']['done']:.1f}" for x in xs if x is not best and x["moving"]["done"] < best["moving"]["done"] - 0.5],
        "others": [f"{'>'.join(x['order'])} {x['moving']['done']:.1f}" for x in xs if x is not best],
        "wallhit": m["wallhit"],
    })
picked.sort(key=lambda p: (-p["tipsLo"] - p["tipsHi"], p["id"] != "HOG_RIDER", -len(p["order"]), p["done"]))
json.dump(picked, open(os.path.join(BUILD, "picked.json"), "w"), indent=1)
for p in picked:
    print(f"{p['id']:13} {p['label']:42} {p['done']:5.1f} / {str(p['stillDone']):5}  spare {p['spare']}  rest {p['rest']}  last {p['last']} park {p['park']}  {', '.join(p['shots'])}  {('FASTER: ' + ';'.join(p['faster'])) if p['faster'] else ''}")
