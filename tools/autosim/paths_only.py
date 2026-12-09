#!/usr/bin/env python3
"""PATHS ONLY (init menu) with "Pause at each point": every routine, red/blue, moving on/off, pause 0/3/10 s, start delay
0/15 s, POLLEN camera off, no POLLEN, the HIVE camera seeing an untipped HIVE, FLOWERs solid.
usage: ./paths_only.py OUT_PREFIX [extra -D options...]   (AUTOSIM_BUILD=dir, P=parallel runs)
Writes OUT_PREFIX.txt (summary, failures, red/blue point mismatches) and OUT_PREFIX.raw (every run, step by step).
Fails: not finished, an error, not parked, past the middle (G402), a turn over 30 deg at a FLOWER, within 0.5 in. of a
FLOWER, hitting a FLOWER over 15 in/s (a match meets the alliance FLOWER at ~10), a wall hit over 15 in/s, a stalled leg, legs other than in the routine's other runs
(every pause / delay, red and blue must drive the same legs); with a pause: a path without its pause, a pause that ends
over 1 in. / 3 deg from its point (more where the point is inside a FLOWER on purpose: the AF grab, 1.5 in.) or shorter
than set. Blue pause points must be red's reflected: (144 - x, 144 - y, heading + 180)."""
import sys, subprocess, re, os, concurrent.futures as cf, math
HERE = os.path.dirname(os.path.abspath(__file__))
build = os.path.join(HERE, os.environ.get('AUTOSIM_BUILD', '.build')); out = sys.argv[1]; extra = sys.argv[2:]
routines = re.findall(r'^    ([A-Z_]+)\("', open(os.path.join(HERE, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Routine.java')).read(), re.M)
routines = [r for r in routines if r != 'PATH_TEST']
legs = set(re.findall(r'^    ([A-Z_]+)\(', open(os.path.join(HERE, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Leg.java')).read(), re.M))
jobs = [(s, r, m, pz, dl) for r in routines for s in ('RED', 'BLUE') for m in ('false', 'true') for pz in ('0', '3', '10') for dl in ('0', '15')]
def run(j):
    s, r, m, pz, dl = j
    cmd = ['java', '-Dset.AutoBlocks.PATHS_ONLY=true', '-Dset.BioBuzzAuto.pauseSec=' + pz, '-Dset.BioBuzzAuto.startDelaySec=' + dl,
           '-Dpreload=0', '-Dnocurrent', '-Dhivecam=untipped', '-Dflowers=solid', *extra,
           '-cp', 'out', 'FastSim', s, r, m, '400', 'x']
    o = subprocess.run(cmd, cwd=build, capture_output=True, text=True, timeout=600).stdout
    return j, o
res = {}
with cf.ThreadPoolExecutor(int(os.environ.get('P', '4'))) as ex:
    for j, o in ex.map(run, jobs): res[j] = o
open(out + '.raw', 'w').write('\n'.join('=== %s %s %s pause=%s delay=%s\n%s' % (*j, o) for j, o in res.items()))
FRONT, DEPTH, HALF = 9.48, 5.04, 3.5  # RobotShape.FRONT, FLOWER_DEPTH, FLOWER_HALF_WIDTH
FLOWERS = [(0, 46.813, 'x'), (46.662, 144, 'y'), (144, 144 - 46.813, 'x'), (144 - 46.662, 0, 'y')]  # FieldPoses AF / SF grab, red then blue
def inside(x, y):
    """How far (in.) the front plate would be inside a FLOWER with the robot's center at (x, y), facing it."""
    most = 0
    for fx, fy, along in FLOWERS:
        lateral, dist = (abs(y - fy), abs(x - fx)) if along == 'x' else (abs(x - fx), abs(y - fy))
        if lateral < HALF + 7: most = max(most, DEPTH + FRONT - dist)
    return most
bad = []
pts = {}
seq = {}
for j, o in res.items():
    s, r, m, pz, dl = j; why = []
    g = lambda pat: re.search(pat, o)
    if 'finished=true' not in o: why.append('did not finish')
    if re.search(r'Exception|Error', o): why.append('error: ' + (g(r'(\S*(Exception|Error)[^\n]*)').group(1)[:120]))
    d = g(r'distToPark=([\d.]+)')
    if not d or float(d.group(1)) >= 2: why.append('not parked (%s)' % (d.group(1) if d else '?'))
    mm = g(r'past the middle ([-\d.]+) in \(([^)]*\))')
    if mm and float(mm.group(1)) > 0: why.append('crossed the middle %s in (%s)' % (mm.group(1), mm.group(2)))
    mm = g(r'widest turn at a FLOWER (\d+) deg \(([^)]*\))')
    if mm and int(mm.group(1)) > 30: why.append('turned %s deg at a FLOWER (%s)' % (mm.group(1), mm.group(2)))
    mm = g(r'passing a FLOWER: ([-\d.]+) in \(([^)]*\))')
    if mm and float(mm.group(1)) < 0.5: why.append('passed %s in from a FLOWER (%s)' % (mm.group(1), mm.group(2)))
    mm = g(r'wall hit (\d+) in/s at ([^\n|]*)')
    if mm and int(mm.group(1)) > 15: why.append('wall hit %s in/s at %s' % (mm.group(1), mm.group(2).strip()))
    if 'STALLED' in o: why.append('stalled: ' + ';'.join(re.findall(r'\d+\.\d+s  (\S[^\n]*STALLED)', o))[:150])
    mm = g(r'flowers: solid \| hit one at (\d+) in/s \(([^\n]*)\)')
    if mm and int(mm.group(1)) > 15: why.append('hit a FLOWER at %s in/s (%s)' % (mm.group(1), mm.group(2)))
    driven = []
    for name in re.findall(r'^ *\d+\.\d+s  ([A-Z_]+)\b', o, re.M):
        if name in legs and (not driven or driven[-1] != name): driven.append(name)
    seq[j] = driven
    if pz != '0':
        mm = g(r'pauses: (\d+) after (\d+) paths \((\d+) re-planned\) \| at the end of a pause: Pedro up to ([\d.]+) in\. / (\d+) deg from its point \(([^|]*)\), real up to ([\d.]+) in\. \| shortest ([\d.]+) s of ([\d.]+) \| stalled legs (\d+)')
        if not mm: why.append('no pause summary')
        else:
            n, paths, rp, miss, deg, at, real, short, want, st = mm.groups()
            if n != paths: why.append('%s pauses for %s paths' % (n, paths))
            if int(deg) > 3: why.append('pause ended %s deg from its point (%s)' % (deg, at))
            for px, py, d in re.findall(r'\|\| +[\d.]+s paused [\d.]+ s after [^\n]*?: point \(([-\d.]+), ([-\d.]+), [-\d.]+ deg\), Pedro ([\d.]+) in\.', o):
                if float(d) > max(1.0, inside(float(px), float(py)) + 0.3):
                    why.append('pause ended %s in from its point (%s, %s)' % (d, px, py)); break
            if float(short) < float(want) - 0.1: why.append('a pause lasted only %s s' % short)
        if 'not understood' in o: why.append('PAUSED line not understood')
        pts[j] = [tuple(map(float, x)) for x in re.findall(r'point \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)', o)]
    if why: bad.append('%s %s moving=%s pause=%s delay=%s: %s' % (s, r, m, pz, dl, '; '.join(why)))
# every leg driven: the same legs whatever the pause / delay / alliance
for (s, r, m, pz, dl), d in seq.items():
    ref = seq[('RED', r, m, '0', '0')]
    if d != ref: bad.append('%s %s moving=%s pause=%s delay=%s: legs %s, but %s with no pause or delay' % (s, r, m, pz, dl, ' > '.join(d), ' > '.join(ref)))
# blue = point reflection of red: (144-x, 144-y, h+180)
mir = []
for (s, r, m, pz, dl), p in pts.items():
    if s != 'RED': continue
    b = pts.get(('BLUE', r, m, pz, dl))
    if b is None: continue
    if len(b) != len(p): mir.append('%s moving=%s pause=%s delay=%s: red %d points, blue %d' % (r, m, pz, dl, len(p), len(b))); continue
    for (x, y, h), (bx, by, bh) in zip(p, b):
        dh = abs(((h + 180 - bh) + 180) % 360 - 180)
        if abs(144 - x - bx) > 0.15 or abs(144 - y - by) > 0.15 or dh > 1.5:
            mir.append('%s moving=%s pause=%s delay=%s: red (%.1f, %.1f, %.0f) -> blue (%.1f, %.1f, %.0f), want (%.1f, %.1f, %.0f)' % (r, m, pz, dl, x, y, h, bx, by, bh, 144 - x, 144 - y, (h + 180) % 360))
            break
times = sorted(float(re.search(r'finished=\w+ at ([\d.]+)s', o).group(1)) for o in res.values() if re.search(r'finished=\w+ at ([\d.]+)s', o))
summary = '%d runs, %d failed, %d red/blue point mismatches; longest run %.1f s' % (len(res), len(bad), len(mir), times[-1] if times else -1)
open(out + '.txt', 'w').write(summary + '\n' + '\n'.join(bad) + '\n-- mirror\n' + '\n'.join(mir) + '\n')
print(summary); print('\n'.join(bad[:60])); print('-- mirror'); print('\n'.join(mir[:20]))
