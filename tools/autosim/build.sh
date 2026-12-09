#!/bin/sh
# Compiles the simulator: Pedro 3.0.2 + Ivy 1.1.1 + this repo's auto code + stand-ins for the hardware (stubs/),
# with every clock read swapped for a simulated clock, so a 30 s auto runs in well under a second.
set -e
cd "$(dirname "$0")"
H=$(pwd); T=$H/../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode
[ -d .deps/PedroPathing ] || { echo "run ./setup.sh first"; exit 1; }
rm -rf .build/src .build/out && mkdir -p .build/src .build/out
cp -r .deps/PedroPathing/core/src/main/java/com .build/src/
cp -r .deps/Ivy/core/src/main/java/com .deps/Ivy/pedro/src/main/java/com .build/src/
cp -r stubs/. sim/. .build/src/
A=.build/src/org/firstinspires/ftc/teamcode
mkdir -p $A/auto && cp $T/auto/*.java $A/auto/
for f in Alliance.java MatchState.java pedro/CorrectedLocalizer.java opmodes/BioBuzzAuto.java opmodes/RedAuto.java opmodes/BlueAuto.java \
  subsystems/intake/IntakeCommands.java subsystems/intake/IntakeConstants.java subsystems/intake/IntakeCountConstants.java subsystems/intake/IntakeBallCounter.java subsystems/pollen/PollenCommands.java \
  subsystems/pollen/PollenMap.java subsystems/shooter/FlywheelCommands.java subsystems/turret/TurretCommands.java \
  subsystems/turret/TurretConstants.java subsystems/shooter/FlywheelConstants.java; do mkdir -p $(dirname $A/$f); cp $T/$f $A/$f; done
grep -rl "System.nanoTime()\|System.currentTimeMillis()" .build/src | xargs sed -i \
  's/System\.nanoTime()/simclock.Clock.nanoTime()/g; s/System\.currentTimeMillis()/simclock.Clock.millis()/g'
javac -nowarn -source 8 -target 8 -d .build/out $(find .build/src -name "*.java") 2>&1 | grep -v "^warning\|^Note\|bootstrap\|Picked up" || true
ls .build/out/FastSim.class >/dev/null && echo "ok: built"
