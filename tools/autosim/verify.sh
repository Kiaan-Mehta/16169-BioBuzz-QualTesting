#!/bin/sh
# Every routine, red and blue, shooting on the move on/off, POLLEN camera on/off: one line each.
# Look for: finished=true, off-side-or-out-of-reach=0 (no volley leaves the up CELL's half or turret reach),
# holds=0 (no load kept), distToPark ~0, and the wall-hit speed.
# Extra sim options go in SIM_OPTS, e.g. SIM_OPTS=-Dshooter=real ./verify.sh (turret and flywheel take real time).
cd "$(dirname "$0")/${AUTOSIM_BUILD:-.build}"
R=$(grep -o '^    [A-Z_]*("' ../../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Routine.java | tr -d ' ("' | grep -v PATH_TEST)
for r in $R; do for s in RED BLUE; do for m in true false; do for c in off camera; do
  echo "$s $r $m $c: $(java $SIM_OPTS -cp out FastSim $s $r $m 34 - $c 2>&1 | grep -v 'Picked up' | tr '\n' ' ')"
done; done; done; done
