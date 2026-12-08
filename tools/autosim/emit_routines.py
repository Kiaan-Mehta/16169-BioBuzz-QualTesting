#!/usr/bin/env python3
"""Rewrites the routine list in Routine.java from picked.json."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, ".build")
AUTO = os.path.join(HERE, "..", "..", "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto") + "/"
import json
p = AUTO + "Routine.java"
s = open(p).read()
picked = json.load(open(os.path.join(BUILD, "picked.json")))
f = lambda v: "null" if v is None else (str(int(v)) if v == int(v) else str(v))
lines = []
for r in picked:
    desc = f"{r['where']}; shots: {', '.join(r['shots'])}; sim {r['done']:.1f} s, start delay up to {f(r['spare'][0])} s"
    last = "null" if r["last"][0] is None else "need(" + ", ".join(f(v) for v in r["last"]) + ")"
    park = f"need({f(r['park'][0])}, {f(r['park'][1])})"
    order = "".join(", " + o for o in r["order"])
    rest = "rest(moving(" + ", ".join(f(v) for v in r["rest"][0]) + "), stopped(" + ", ".join(f(v) for v in r["rest"][1]) + "))"
    lines.append(f'    {r["id"]}("{r["label"]}", "{desc}",\n            {last}, {park}, {rest}{order}),')
a = s.index("public enum Routine {") + len("public enum Routine {\n")
b = s.index("    PATH_TEST(")
s = s[:a] + "\n".join(lines) + "\n\n" + s[b:]
open(p, "w").write(s)
