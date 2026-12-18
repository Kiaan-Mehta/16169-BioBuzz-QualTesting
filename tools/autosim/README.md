# autosim: the auto, in a simulator, a hundred times a minute

This runs the real auto code (`auto/`, `BioBuzzAuto`, Pedro Pathing 3.0.2, Ivy 1.1.1) against a simulated robot and
field, with every clock read swapped for a simulated clock, so a 30 s auto takes under half a second. The robot model
(`sim/FastSim.java`, `SimLoc`) uses the team's Foresight tuning (top speeds, deceleration), and the field has walls the
robot can't drive through. The flywheel, turret, intake, dropdown, HIVE camera and POLLEN camera are stand-ins
(`stubs/`): by default the turret is on target at once and the flywheel takes 0.8 s to spin up from zero and is
then always ready (`-Dshooter=real` models both instead, below), the POLLEN camera sees fake balls within 30 deg and
12.6-72 in. The intake holds real balls: 4 preloaded, 4 on each FLOWER and in the GARDEN, coming in along the pickup
drive; a feed empties it at 4 balls per 0.2 s. The auto counts by the plan (its intake-current count was removed on
2026-12-16, and with it the sim's current model and `-Dnocurrent`). Each run checks every volley's counted number
against what was really in the robot.

    ./setup.sh     # once: fetches Pedro Pathing v3.0.2 and Ivy v1.1.1 into .deps
    ./build.sh     # compiles the sim from the repo's current code into .build
    ./run.sh       # regenerates Leg.java (travel legs), Routine.java (the menu) and menu/data.json (~2 min)
    ./verify.sh    # every routine x red/blue x shooting on/off x camera on/off, one line each
    ./verify.sh > verify.txt && python3 check_verify.py verify.txt   # pass/fail, as CI runs it
    SIM_OPTS=-Dshooter=real ./verify.sh   # the same, with the turret and flywheel taking real time
    ./sweep.sh > sweep.txt && python3 check_verify.py sweep.txt   # the same matrix under 16 more settings (~15 min; CAMS=off: half)
    ./tipcheck.sh                                                  # the HIVE tip check: TIPs that don't happen, a late or blind camera  (turns the tip check on; it is off by default)
    ./pinsweep.sh > pins.txt && python3 check_verify.py pins.txt  # pinned by another robot for 2 s at 14 times (DUR=4 for 4 s)

One run, from `.build`:

    java -cp out FastSim RED HOG_RIDER true 34 x             # routine, shoot on the move, timeline
    java -cp out FastSim BLUE ORDER:GDN,SF,AF false 34 x     # any order, stop to shoot
    java -cp out FastSim RED AF_SF true 34 x camera          # POLLEN camera on, with test balls
    java -Dbump=8,12,-12,35 -cp out FastSim RED HOG_RIDER true 34 x   # shoved 17 in. and 35 deg at 8 s
    java -Dset.Aim.AIM_REACH_DEG=60 -cp out FastSim RED HOG_RIDER true 34 x   # try a tuning value
    java -Dshort=AF:1,GDN:2 -cp out FastSim RED HOG_RIDER true 34 x   # first take misses balls: watch the retries
    java -Dmid=2 -cp out FastSim RED HOG_RIDER true 34 x               # 2 POLLEN in the middle lane (camera off)
    java -Dset.org.firstinspires.ftc.teamcode.subsystems.intake.Intake.ACTUAL_OFFSET=-0.4 ...   # empty level drifted
    java -Dset.org.firstinspires.ftc.teamcode.subsystems.intake.Intake.ACTUAL_PER_BALL_SCALE=0.8 ...   # miscalibrated
    java -Dvmax=92,77.7 -cp out FastSim RED HOG_RIDER true 34          # what-if top speeds (535 rpm free is 114.7 in/s)
    java -Dshooter=real -Dbattery=12.2 -cp out FastSim RED HOG_RIDER false 34 x   # a used battery (below)
    java -Dshooter=real -cp out FastSim RED HOG_RIDER true 34 x        # turret slews, flywheel spins up and recovers
    java -Dshooter=real -DflyTau=0.4 -DflyCoast=3 ...                  # flywheel time constants (s), once measured
    java -Drest=12,8,4 -cp out FastSim RED ORDER:AF,SF,MID true 34 x   # an order with camera grabs / retries allowed
    java -Dset.BioBuzzAuto.startDelaySec=15 -cp out FastSim RED HOG_RIDER false 40 x   # init-menu settings too
    java -Dset.AutoBlocks.PATHS_ONLY=true -Dset.BioBuzzAuto.pauseSec=2 -Dpreload=0 -cp out FastSim RED HOG_RIDER false 300 x
    java -Dfault=nospin -cp out FastSim RED HOG_RIDER false 40 x       # flywheel never gets to speed
    java -Dfault=nanpose@6:0.3,pin@10:2 -cp out FastSim RED HOG_RIDER false 34 x   # Pinpoint NaN 6-6.3 s, pinned 10-12 s
    java -Ddelay=3 -cp out FastSim RED HOG_RIDER false 34 x          # the menu's start delay (AUTO still ends 30 s after START)

Each run prints when it finished, volleys, feeding loops spent off the up CELL's half or out of turret reach (must be
0), loads held, how hard it hit a wall, a `POLLEN:` line (balls shot vs counted, miscounted volleys, skipped empty
volleys, retries, and for each volley how long it waited for the turret, the flywheel and anything else), a
`time:` line (drive / turn / pickup / count / shoot / wait, with the shoot time split into waiting for the turret,
the flywheel, other, the feed itself, and the rest of the leg after it), and with `x` every step with its time and
pose (`##` lines show what each pickup really gave; the trace adds turret and flywheel values with `-Dshooter=real`).

The robot in the sim has the CAD's shape (`auto/RobotShape`): its footprint and the dropdown (down, and every 8 deg
of its swing) are what touch the walls. Each run prints a `geometry:` line:

- `dropdown swings near a wall=N`: loops where the dropdown was moving within 5 in. of a wall (must be 0), and the
  closest it came;
- `widest turn at a FLOWER`: the most the robot was turned off square to a FLOWER's wall while close enough that a
  corner or the down dropdown could sweep into it (`RobotShape.FLOWER_HOLD_IN`);
- `at a FLOWER: front, dropdown`: how close the front plates and the down dropdown got to the wall at a FLOWER;
- `passing a FLOWER`: how close the footprint came to a FLOWER it wasn't taking. The FLOWER's size is assumed
  (`RobotShape.FLOWER_DEPTH` / `HALF_WIDTH`): measure one and correct it.

And a `rules:` line for the game rules (auto/README, "The game rules the autos follow"): how far any part of the
robot got past the middle (G402, negative: it stayed that far short), how far into the LOADING ZONE it ends (PARK),
and how soon after a HIVE TIP it was under the HIVE with the intake on (G409).

`-Dbattery=V` (2026-12-17): the battery's voltage at rest; none = the robot as tuned, as before. The drive motors push
with power x volts / `-DtunedV` (13.0, the battery the Foresight tune stands for) and the battery dips by up to `-Dsag`
(0.8 V) at full drive power; the flywheel heads for 6000 rpm x power x volts / 13 with its power scaled as the real
one does; the Control Hub's voltage reading (pedro/VoltageDrive, the modular autos' drive boost) is the dipped voltage.
A `battery:` line gives the lowest voltage and the boost used. Each run also prints `shot from`: every volley's real
distance from the turret pivot to the up CELL while it fed ("(tuned spot)": a tuned-spot volley, AutoBlocks.SPOT_EXACT;
CI fails one outside 36 +/- 0.5 in. unless it says "gave up"), and `tuned spots by geometry` (both must be 36.000). The
HIVE tracker stand-in aims where the real one does (TurretConstants' HIVE center, (71.5, 70.6)); until 2026-12-17 it
used (72, 72), 1.5 in. off.

Hardware faults (`-Dfault=a,b@t:dur`, `sim/simclock/Faults.java`): `nospin` (the flywheel never gets to speed),
`turretstuck` (never on target), `blindcam` (the POLLEN camera sees
nothing), `nanpose@t:dur` (the Pinpoint reports NaN; the sim, like a REV hub, turns a NaN motor power into 0) and
`pin@t:dur` (another robot holds ours where it is; with a pause, FastSim's `pauses:` line gives the drive power into
it once the stall guard has had STALL_MS to see it). `-Dinitnudge=dx,dy`: the robot is slid into its start spot after INIT, so
the Pinpoint reads (dx, dy) in. off (the pauses' "real" column shows it). `-Dflowers=solid`: the FLOWERs stop the robot like walls
(`flowers:` line: the fastest hit). `-Dhivecam=untipped`: the HIVE camera keeps seeing the HIVE as it
was at the start, as in PATHS ONLY on a real field (nothing is scored, so it never tips), and puts that CELL back
0.1 s after the routine's planned TIP changes it, like the real tracker. `-Dshort=AF:2` is a FLOWER that gives 2 fewer, `-Dpreload=0`
starts empty (PATHS ONLY and SHOOTING OFF are run that way). The last two lines of every run: `rules:` also gives
how far into the LOADING ZONE the robot is when AUTO ends, 30 s after START (the start delay counts), and how many
loops a 5th POLLEN was there for a running intake with 4 on board (G407); `end:` the POLLEN on board at 30 s.

`sweep.sh` runs the verify matrix (every routine, red and blue, shooting on the move on/off, camera off/on) under:
start delay 5 s and 15 s (the menu's most), a flywheel that settles 3% under its target (`offspeed`), PATHS ONLY with and without a 2 s pause, SHOOTING OFF,
`-Dshooter=real` (also with a 15 s delay), and the faults above (a FLOWER or the GARDEN short too). Lines are tagged `camera/CONFIG`.

`./paths_only.py OUT [options]` checks PATHS ONLY with "Pause at each point" (init menu): every routine, red and blue,
shoot on the move on and off, pause 0 / 3 / 10 s, start delay 0 / 15 s, POLLEN camera off, no POLLEN, the HIVE camera seeing an untipped HIVE (`-Dhivecam=untipped`) and the FLOWERs solid (`-Dflowers=solid`:
the robot's outline stops at a FLOWER like at a wall; the alliance FLOWER's grab point is 1.5 in. inside it on purpose).
Every run must drive the same legs as its routine with no pause or delay (red and blue alike) and end parked; every path
must end in its pause, each pause must end within 1 in. / 3 deg of its point (or as close as the FLOWER lets it, plus
0.3 in.) and last as long as set (FastSim's `pauses:` line and the `||` lines with `x`), and blue's points must be red's
reflected. It also fails a stalled leg, a FLOWER turn over 30 deg, a pass within 0.5 in. of a FLOWER, hitting a FLOWER
over 15 in/s (a match meets the alliance FLOWER at ~10 in/s) and crossing the middle (G402). Results in OUT.txt, every run in OUT.raw.

`check_verify.py` fails a run that doesn't finish or park, feeds from the wrong half or out of reach, still has
POLLEN on board when AUTO ends (`end: POLLEN on board at 30 s=..., at the end=...`), miscounts a volley, moves the dropdown near a wall, turns more than 30 deg next to a FLOWER, comes within
0.5 in. of a FLOWER it is passing, crosses the middle, ends less than 1 in. into the LOADING ZONE, or is under the
HIVE with the intake on less than 1 s after a TIP. Also: less than 1 in. into the LOADING ZONE when AUTO ends,
a 5th POLLEN offered to a running intake with 4 on board (G407), or a volley skipped while it really holds POLLEN.
Every volley must be fed with the team's ball count set to its counted (or planned) POLLEN (`ball count N` in the
POLLEN line), and every feed must start the team's shot boost (`shot boosts=`, which must equal `volleys=`).
With a shooter fault it can't score, so a held load and the volley counts aren't checked; SHOOTING OFF is a test
mode that keeps everything it picks up, so neither are they nor G407; PATHS ONLY with a pause runs past 30 s by
design, so PARK is judged where it ends. A volley held for a while because the up CELL is out of reach (`holds=1`:
the HIVE didn't tip as planned, e.g. a FLOWER gave 3) is the right call, not a failure; the summary line counts
those runs.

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
