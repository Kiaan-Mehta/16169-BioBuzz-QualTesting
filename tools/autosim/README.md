# autosim: the auto, in a simulator, a hundred times a minute

This runs the real auto code (`auto/`, `BioBuzzAuto`, Pedro Pathing 3.0.2, Ivy 1.1.1) against a simulated robot and
field, with every clock read swapped for a simulated clock, so a 30 s auto takes under half a second. The robot model
(`sim/FastSim.java`, `SimLoc`) uses the team's Foresight tuning (top speeds, deceleration), and the field has walls the
robot can't drive through. The flywheel, turret, intake, dropdown, HIVE camera and POLLEN camera are stand-ins
(`stubs/`): by default the turret is on target at once and the flywheel takes 0.8 s to spin up from zero and is
then always ready (`-Dshooter=real` models both instead, below), the POLLEN camera sees fake balls within 30 deg and
12.6-72 in. The intake holds real balls: 4 preloaded, 4 on each FLOWER and in the GARDEN, coming in along the pickup
drive; a feed empties it at 4 balls per 0.2 s. Its roller current is 1.2 A + 0.6 A per ball, with 0.12 A of noise and
a start-up spike, and the auto's current count is calibrated to that (so it is the main count, as on the robot).
Each run checks every volley's counted number against what was really in the robot.

    ./setup.sh     # once: fetches Pedro Pathing v3.0.2 and Ivy v1.1.1 into .deps
    ./build.sh     # compiles the sim from the repo's current code into .build
    ./run.sh       # regenerates Leg.java (travel legs), Routine.java (the menu) and menu/data.json (~2 min)
    ./verify.sh    # every routine x red/blue x shooting on/off x camera on/off, one line each
    SIM_OPTS=-Dshooter=real ./verify.sh   # the same, with the turret and flywheel taking real time

One run, from `.build`:

    java -cp out FastSim RED HOG_RIDER true 34 x             # routine, shoot on the move, timeline
    java -cp out FastSim BLUE ORDER:GDN,SF,AF false 34 x     # any order, stop to shoot
    java -cp out FastSim RED AF_SF true 34 x camera          # POLLEN camera on, with test balls
    java -Dbump=8,12,-12,35 -cp out FastSim RED HOG_RIDER true 34 x   # shoved 17 in. and 35 deg at 8 s
    java -Dset.Aim.AIM_REACH_DEG=60 -cp out FastSim RED HOG_RIDER true 34 x   # try a tuning value
    java -Dshort=AF:1,GDN:2 -cp out FastSim RED HOG_RIDER true 34 x   # first take misses balls: watch the retries
    java -Dmid=2 -cp out FastSim RED HOG_RIDER true 34 x               # 2 POLLEN in the middle lane (camera off)
    java -Dnocurrent -cp out FastSim RED HOG_RIDER true 34 x           # current count not calibrated
    java -Dset.org.firstinspires.ftc.teamcode.subsystems.intake.Intake.ACTUAL_OFFSET=-0.4 ...   # empty level drifted
    java -Dset.org.firstinspires.ftc.teamcode.subsystems.intake.Intake.ACTUAL_PER_BALL_SCALE=0.8 ...   # miscalibrated
    java -Dvmax=92,77.7 -cp out FastSim RED HOG_RIDER true 34          # what-if top speeds (535 rpm free is 114.7 in/s)
    java -Dshooter=real -cp out FastSim RED HOG_RIDER true 34 x        # turret slews, flywheel spins up and recovers
    java -Dshooter=real -DflyTau=0.4 -DflyCoast=3 ...                  # flywheel time constants (s), once measured
    java -Drest=12,8,4 -cp out FastSim RED ORDER:AF,SF,MID true 34 x   # an order with camera grabs / retries allowed

Each run prints when it finished, volleys, feeding loops spent off the up CELL's half or out of turret reach (must be
0), loads held, how hard it hit a wall, a `POLLEN:` line (balls shot vs counted, miscounted volleys, skipped empty
volleys, retries, and for each volley how long it waited for the turret, the flywheel and anything else), a
`time:` line (drive / turn / pickup / count / shoot / wait, with the shoot time split into waiting for the turret,
the flywheel, other, the feed itself, and the rest of the leg after it), and with `x` every step with its time and
pose (`##` lines show what each pickup really gave; the trace adds turret and flywheel values with `-Dshooter=real`).

`-Dshooter=real`: the turret swings at `TurretConstants.SERVO_MAX_DEG_PER_SEC` within its limits and is on target
inside `ON_TARGET_TOLERANCE_DEG`; the flywheel runs the real control law against a motor with a 0.6 s time constant
(`-DflyTau`), coasts down with 4 s (`-DflyCoast`), uses the shot table for the real distance, and is ready inside
the real window. Those two time constants are guesses: measure them on the robot.

What `run.sh` does:

1. `LegGen` + `setlegs.py`: `Router` plans a travel leg between every pair of pickup ends; written into `Leg.java`.
2. `search.py`: every order of AF / SF / MID / GDN (and a second middle sweep at the end), both shooting modes, plus
   runs with 4 loose balls in the middle in both modes (for the tip range, to make sure a full middle load still has
   a CELL, and so the time checks cover a full middle).
3. `pick.py`: drops orders that hold a load, shoot from the wrong side, hit a wall faster than 20 in/s, don't park
   or finish later than 28.5 s (HogRider 29.5); keeps the fastest per set (HogRider is always kept for its set);
   works out the time checks (`need`, measured from the start of each piece, the volley before it included, and the
   worst of the runs), the time the plan still needs after each pickup (`rest`) and the name; `emit_routines.py`
   writes `Routine.java`.
4. `record.py` + `build_data.py`: recordings of every routine for the menu page (`menu/index.html` + `data.json`).

The simulator is a model: real times will differ. Time the real robot, adjust `SimLoc` until the simulator agrees,
and rerun `run.sh`.
