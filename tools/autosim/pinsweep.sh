#!/bin/sh
# Pinned by another robot at every stage of the auto: each routine (red, both shooting modes) with the robot held
# still for DUR seconds starting at each time in TIMES (s after START). Lines are tagged "off/pin@T:DUR" like
# sweep.sh, for check_verify.py:   ./pinsweep.sh > pins.txt && python3 check_verify.py pins.txt
# TIMES="2 4" DUR=3 SIDES="RED BLUE" ./pinsweep.sh   to change what's tried. Runs P (default 2) at a time.
cd "$(dirname "$0")/${AUTOSIM_BUILD:-.build}"
R=$(grep -o '^    [A-Z_]*("' ../../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Routine.java | tr -d ' ("' | grep -v PATH_TEST)
TIMES=${TIMES:-"1 2.5 4 5.5 7 8.5 10 11.5 13 14.5 16 17.5 19 20.5"}
DUR=${DUR:-2}
SIDES=${SIDES:-RED}
for t in $TIMES; do for r in $R; do for s in $SIDES; do for m in true false; do
  echo "$t|$r|$s|$m"
done; done; done; done | xargs -P "${P:-2}" -I{} sh -c '
  IFS="|"; set -- $(echo "{}"); unset IFS
  out=$(java -Dfault=pin@$1:'"$DUR"' $EXTRA -cp out FastSim $3 $2 $4 34 - off 2>&1 | grep -v "Picked up" | tr "\n" " ")
  echo "$3 $2 $4 off/pin@$1:'"$DUR"': $out"'
