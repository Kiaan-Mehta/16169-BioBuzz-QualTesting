#!/usr/bin/env python3
"""
Turn a Pedro Pathing visualizer export (.pp.json) into lines you can paste into Leg.java.

    python3 tools/pp_to_legs.py MyPath.pp.json
    python3 tools/pp_to_legs.py MyPath.pp.json --names TO_FLOWER,FLOWER_INTAKE,BACKOUT

Draw on the RED side; blue is generated in code. Each path in the file becomes one leg,
starting where the previous one ended. Named paths in the visualizer keep their names.
"""
import argparse
import json
import re
import sys


def fmt(v):
    return f"{v:.3f}".rstrip("0").rstrip(".")


def leg_name(line, index, names):
    if names and index < len(names):
        return names[index]
    raw = (line.get("name") or "").strip()
    if raw:
        return re.sub(r"\W+", "_", raw).strip("_").upper()
    return f"PATH_{index + 1}"


def heading_expr(h, warnings, name):
    kind = h.get("type", "tangential")
    rev = bool(h.get("reverse"))
    if kind == "tangential":
        return "Heading.reverseTangent()" if rev else "Heading.tangent()"
    if kind == "constant":
        return f"Heading.constant({fmt(h.get('degrees', 0))})"
    if kind == "linear":
        s, e = h.get("startDeg", 0), h.get("endDeg", 0)
        if rev:
            warnings.append(f"{name}: linear heading marked 'reverse' (long way round); "
                            f"generated as the short way. Check it.")
        if abs(s - e) < 1e-9:
            return f"Heading.constant({fmt(s)})"
        return f"Heading.linear({fmt(s)}, {fmt(e)})"
    warnings.append(f"{name}: heading type '{kind}' isn't supported; using tangent.")
    return "Heading.tangent()"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--names", help="comma-separated leg names, in path order")
    args = ap.parse_args()

    data = json.load(open(args.file))
    names = [n.strip().upper() for n in args.names.split(",")] if args.names else []
    lines = {l["id"]: l for l in data["lines"]}
    order = [s["lineId"] for s in data.get("sequence", []) if s.get("kind") == "path"] \
        or [l["id"] for l in data["lines"]]

    sp = data["startPoint"]
    prev = (sp["x"], sp["y"])
    warnings = []
    out = [f"// generated from {args.file.split('/')[-1]}",
           f"// START = pose({fmt(sp['x'])}, {fmt(sp['y'])}, {fmt(sp.get('headingDeg', 0))})"]

    for i, lid in enumerate(order):
        line = lines[lid]
        name = leg_name(line, i, names)
        h = line.get("heading", {})
        pts = [prev] + [(c["x"], c["y"]) for c in line.get("controlPoints", [])] \
            + [(line["endPoint"]["x"], line["endPoint"]["y"])]
        pose_args = ", ".join(
            (f"ctrl({fmt(x)}, {fmt(y)})" if 0 < k < len(pts) - 1 else f"p({fmt(x)}, {fmt(y)})")
            for k, (x, y) in enumerate(pts))
        sep = "," if i < len(order) - 1 else ";"
        out.append(f"/* Path {i + 1:<2} */ {name}({heading_expr(h, warnings, name)}, {pose_args}){sep}")
        for w in ("waitBeforeMs", "waitAfterMs"):
            if line.get(w):
                out.append(f"    // {w} = {line[w]} -> add b.pause({line[w]}) in the routine")
        prev = pts[-1]

    if order:
        first = lines[order[0]].get("heading", {})
        if first.get("type") in ("linear", "constant"):
            start_h = first.get("startDeg", first.get("degrees"))
            if start_h is not None and abs(start_h - sp.get("headingDeg", 0)) > 1:
                warnings.append(f"Start heading is {fmt(sp.get('headingDeg', 0))} deg but the first path "
                                f"begins at {fmt(start_h)} deg; the robot will snap-turn at the start.")

    print("\n".join(out))
    print("\n// p(x, y) = a point whose heading doesn't matter; swap in a FieldPoses name if one exists.")
    for w in warnings:
        print("WARNING:", w, file=sys.stderr)


if __name__ == "__main__":
    main()
