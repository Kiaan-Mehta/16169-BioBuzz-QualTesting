#!/bin/sh
# Beyond verify.sh: every routine, red and blue, shooting on the move on/off, camera off/on, under each CONFIG below
# (the menu's other settings, the real shooter model, hardware faults). Lines are tagged "camera/CONFIG" for
# check_verify.py:   ./sweep.sh > sweep.txt && python3 check_verify.py sweep.txt
# One config only: ./sweep.sh delay15      Runs 4 at a time (P=8 ./sweep.sh for 8). CAMS=off: camera off only (the
# POLLEN camera is off the robot, so both give the same runs: half the time).
# EXTRA="-Dtipfail=1" ./sweep.sh: the same with extra sim options (here: the preload's TIP doesn't happen, tipcheck.sh).
cd "$(dirname "$0")/${AUTOSIM_BUILD:-.build}"
R=$(grep -o '^    [A-Z_]*("' ../../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/auto/Routine.java | tr -d ' ("' | grep -v PATH_TEST)
A=-Dset.BioBuzzAuto
# name | java options | sim time limit (s)
CONFIGS="delay5|$A.startDelaySec=5|34
delay15|$A.startDelaySec=15|40
paths|-Dset.AutoBlocks.PATHS_ONLY=true -Dpreload=0|34
paths+pause|-Dset.AutoBlocks.PATHS_ONLY=true $A.pauseSec=2 -Dpreload=0|300
shootoff|-Dset.AutoBlocks.SHOOTING=false -Dpreload=0|34
real|-Dshooter=real|34
real+delay15|-Dshooter=real $A.startDelaySec=15|40
uncalibrated|-Dnocurrent|34
uncalibrated+delay15|-Dnocurrent $A.startDelaySec=15|40
nospin|-Dfault=nospin|40
offspeed|-Dfault=offspeed|34
turretstuck|-Dshooter=real -Dfault=turretstuck|40
zerocurrent|-Dfault=zerocurrent|34
blindcam|-Dfault=blindcam|34
short|-Dshort=AF:2,SF:1,GDN:3|34
nanpose|-Dfault=nanpose@6:0.3|34
pin|-Dfault=pin@5:2.5|34"
[ -n "$1" ] && CONFIGS=$(echo "$CONFIGS" | grep "^$1|")
echo "$CONFIGS" | while IFS='|' read -r name opts limit; do
  for r in $R; do for s in RED BLUE; do for m in true false; do for c in ${CAMS:-off camera}; do
    echo "$name|$opts|$limit|$r|$s|$m|$c"
  done; done; done; done
done | xargs -P "${P:-4}" -I{} sh -c '
  IFS="|"; set -- $(echo "{}"); unset IFS
  out=$(java $2 $EXTRA -cp out FastSim $5 $4 $6 $3 - $7 2>&1 | grep -v "Picked up" | tr "\n" " ")
  echo "$5 $4 $6 $7/$1: $out"'
