#!/usr/bin/env python3
"""PATHS ONLY (init menu) with "Pause at each point": every routine, red/blue, moving on/off, pause 0/0.5/2/10, camera off, no POLLEN.
usage: ./paths_only.py OUT_PREFIX [extra -D options...]   (AUTOSIM_BUILD=dir, P=parallel runs)
Writes OUT_PREFIX.txt (summary, failures, red/blue point mismatches) and OUT_PREFIX.raw (every run, step by step).
Fails: not finished, an error, not parked, past the middle, a turn over 30 deg at a FLOWER, within 0.5 in. of a FLOWER,
a wall hit over 15 in/s, a stalled leg; with a pause: a path without its pause, a pause that ends over 1 in. / 3 deg from
its point or shorter than set. Blue pause points must be red's reflected: (144 - x, 144 - y, heading + 180)."""
import sys, subprocess, re, os, concurrent.futures as cf, math
HERE = os.path.dirname(os.path.abspath(__file__))
build = os.path.join(HERE, os.environ.get('AUTOSIM_BUILD', '.build')); out = sys.argv[1]; extra = sys.argv[2:]
routines = re.findall(r'^    ([A-Z_]+)\("', open(os.path.join(HERE, '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Routine.java')).read(), re.M)
routines = [r for r in routines if r != 'PATH_TEST']
jobs = [(s, r, m, pz) for r in routines for s in ('RED', 'BLUE') for m in ('false', 'true') for pz in ('0', '0.5', '2', '10')]
def run(j):
    s, r, m, pz = j
    cmd = ['java', '-Dset.AutoBlocks.PATHS_ONLY=true', '-Dset.BioBuzzAuto.pauseSec=' + pz, '-Dpreload=0', '-Dnocurrent', *extra,
           '-cp', 'out', 'FastSim', s, r, m, '400', 'x']
    o = subprocess.run(cmd, cwd=build, capture_output=True, text=True, timeout=600).stdout
    return j, o
res = {}
with cf.ThreadPoolExecutor(int(os.environ.get('P', '4'))) as ex:
    for j, o in ex.map(run, jobs): res[j] = o
open(out + '.raw', 'w').write('\n'.join('=== %s %s %s pause=%s\n%s' % (*j, o) for j, o in res.items()))
bad = []
pts = {}
for j, o in res.items():
    s, r, m, pz = j; why = []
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
    if pz != '0':
        mm = g(r'pauses: (\d+) after (\d+) paths \((\d+) re-planned\) \| at the end of a pause: Pedro up to ([\d.]+) in\. / (\d+) deg from its point \(([^|]*)\), real up to ([\d.]+) in\. \| shortest ([\d.]+) s of ([\d.]+) \| stalled legs (\d+)')
        if not mm: why.append('no pause summary')
        else:
            n, paths, rp, miss, deg, at, real, short, want, st = mm.groups()
            if n != paths: why.append('%s pauses for %s paths' % (n, paths))
            if float(miss) > 1.0 or int(deg) > 3: why.append('pause ended %s in / %s deg from its point (%s)' % (miss, deg, at))
            if float(short) < float(want) - 0.1: why.append('a pause lasted only %s s' % short)
        if 'not understood' in o: why.append('PAUSED line not understood')
        pts[j] = [tuple(map(float, x)) for x in re.findall(r'point \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)', o)]
    if why: bad.append('%s %s moving=%s pause=%s: %s' % (s, r, m, pz, '; '.join(why)))
# blue = point reflection of red: (144-x, 144-y, h+180)
mir = []
for (s, r, m, pz), p in pts.items():
    if s != 'RED': continue
    b = pts.get(('BLUE', r, m, pz))
    if b is None: continue
    if len(b) != len(p): mir.append('%s moving=%s pause=%s: red %d points, blue %d' % (r, m, pz, len(p), len(b))); continue
    for (x, y, h), (bx, by, bh) in zip(p, b):
        dh = abs(((h + 180 - bh) + 180) % 360 - 180)
        if abs(144 - x - bx) > 0.15 or abs(144 - y - by) > 0.15 or dh > 1.5:
            mir.append('%s moving=%s pause=%s: red (%.1f, %.1f, %.0f) -> blue (%.1f, %.1f, %.0f), want (%.1f, %.1f, %.0f)' % (r, m, pz, x, y, h, bx, by, bh, 144 - x, 144 - y, (h + 180) % 360))
            break
times = sorted(float(re.search(r'finished=\w+ at ([\d.]+)s', o).group(1)) for o in res.values() if re.search(r'finished=\w+ at ([\d.]+)s', o))
summary = '%d runs, %d failed, %d red/blue point mismatches; longest run %.1f s' % (len(res), len(bad), len(mir), times[-1] if times else -1)
open(out + '.txt', 'w').write(summary + '\n' + '\n'.join(bad) + '\n-- mirror\n' + '\n'.join(mir) + '\n')
print(summary); print('\n'.join(bad[:60])); print('-- mirror'); print('\n'.join(mir[:20]))
