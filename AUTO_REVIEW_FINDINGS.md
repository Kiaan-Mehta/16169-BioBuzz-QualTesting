# BIOBUZZ auto review

Part 1 is what I found before changing anything (written first, as asked). Part 2 is what I changed and what the
simulator says each change gained. Part 3 answers your leads one by one, Part 4 is what I tried and dropped or left
alone, and Part 5 is what to test on the real robot.

## Part 1: findings before any change

Baseline is master 86fdb08 with the zip applied. `./verify.sh` reproduces your numbers: 112/112 finish and park,
0 off-side feed loops, 0 miscounted volleys. HogRider takes 18.7 s moving (22.4 s with the camera) and 22.4 s
stopping to shoot (27.1 s with the camera).

I also ran 614 stress runs (scratch suite `suite.py`): short pickups, shoves, start delays, miscalibrated current,
balls in the middle, and the current count off.

Ranked by what each one costs in a match. "Measured" means a sim run on unchanged team code (a `-Dset` toggle, or a
patch in a scratch copy of the sim build). "Estimated" means not run yet.

| # | Problem | Cost today | Evidence |
|---|---------|-----------|----------|
| 1 | **The spare-time budget ignores the start delay and anything unplanned (lead 1).** `setSpareBudget` uses the routine's fixed `spare(...)`. Retries and camera looks spend time the delay already used up. The `need()` checks then drop the last pickup or skip the park. | Up to 4 balls plus PARK per match whenever a start delay meets a short pickup or the camera. Delay suite: 126 of 2224 balls left, 28 of 160 runs not parked, GARDEN skipped 19 times. Example: HogRider, moving, 8 s delay, every pickup short 1: 2 retries, then the GARDEN is skipped, 12 balls instead of 13. With no delay, HogRider + camera + short ends unparked. | measured |
| 2 | **Ivy spends a whole loop on every step hand-off.** Ivy 1.1.1's `sequential` checks a new child only on the next loop, and `parallel`/`race` notice a finished child a loop late. Every label, instant and finished drive costs 20 ms, and nesting adds more: about 8 loops (0.15 s) between a leg ending and the next line-up. | HogRider 18.7 → 16.1 s moving, 22.4 → 19.7 s stopped (sum over 14 autos: −17 s moving, −21 s stopped). On the robot the saving scales with loop time. | measured (scratch patch) |
| 3 | **Crash: `AutoPaths.capUntil` throws on a straight-line path** ("Too few control points"). A re-planned leg is a straight line when `Router` finds no clear curve, for example after a camera grab near the red wall heading to PARK. If that leg then needs a slowed volley, the OpMode dies and the rest of auto is lost. | Rare, but it loses everything left in the auto (park plus a volley). Reproduced with GDN > SF > AF + camera after a timing change. | measured |
| 4 | **Pedro caches each leg's end heading at `follow()`, while the robot is still aiming.** `PathTracker` evaluates the `Heading.aim` interpolator once, while `Aim.aiming` is true, so the hold after a volley leg points the robot at the aim heading (333° at the far FLOWER, not 90°). The robot swings about 25° near the wall/FLOWER until `lineUp` takes over. | About 0.05-0.1 s per volley leg, plus a 25° swing next to the far FLOWER (corner near the wall). | measured |
| 5 | **The last ball of the middle sweep is dropped.** "Empty: no volley" is decided the moment the sweep ends, before the current count has caught a ball that came in during the last ~0.25 s. That ball then fills a slot at the next pickup (G407 stops the intake at 4), or stays in the robot if MID is last. | 1 ball in every `-Dmid=1` run (11 balls over 42 runs). Real balls usually come in earlier (y 50-91), so it is rarer on the field. | measured |
| 6 | **The current count's per-ball step is trusted blindly (lead 5).** At −20 %, retries are wasted and a load is held. At +25 %, missed balls go unnoticed. Nothing measures the step during a match. | miscal suite: 61 balls lost, 124 miscounted volleys, 6 loads held, 4 runs unparked. | measured |
| 7 | **The dropdown stow (0.3 s) and the count check (≤0.25 s) run one after the other** after each FLOWER, while the robot sits still (lead 2). The dropdown lower (0.3 s) also caps every FLOWER line-up. | Upper bound (dropdown time 0): −0.6 s HogRider moving, −1.0 s stopped. Overlapping the two keeps about half. | measured upper bound |
| 8 | **Travel legs start with a turn in place.** `Heading.aim` asks for the full aim heading at the start of a leg, for example 180° → 81° leaving the alliance FLOWER. Foresight saturates the turn and the robot barely moves for 0.6 s, though the volley can't fire for another 1.4 s. | About 0.3-0.6 s per leg that starts far from its aim heading (AF → SF, SF → MID). | traced, estimated |
| 9 | **The camera look waits a full 0.3 s at the look point** after backing off 16 in. The camera was already looking at the same floor the whole way back (lead 3). | −0.3 s per look (CAMERA_LOOK_MS=0 upper bound: HogRider camera 22.4 → 22.1 s, stopped 27.1 → 26.6 s). | measured upper bound |
| 10 | **The sim can't answer lead 4 as written.** The "time:" line counts every loop under a `shoot…` label as "shoot", including the rest of the leg after the volley. The sim turret is on target instantly, and the sim flywheel is ready 0.8 s after start and never again unready. So aim and flywheel waits are zero by construction. | Tooling: the moving-volley time is not proven for the real robot. | code reading |
| 11 | **The volley and step counters in FastSim sample the step label once per loop.** Once hand-offs are same-loop (fix 2), labels such as "empty: no volley" or "short: take it again" can be missed. | Tooling, needed for 2. | measured |
| 12 | **The floor-intake speed cap (35 in/s) sets the middle sweep and GARDEN time.** | 50 in/s would save 0.6 s on HogRider, but only the robot can say whether the rollers still grab at that speed. | measured upper bound, robot question |
| 13 | **The GARDEN approach hits the audience wall at 17-18 in/s** (`GARDEN_LINEUP` y = 7.39 is 0.6 in into the wall). | Odometry slip or POLLEN shaken out on the real robot. | measured (sim wall-hit) |

Small ones, not worth changing now: `AIM_REACH_DEG` 60 (−0.1 s), `ALIGN_BY` 0.85 (−0.1-0.2 s), `INTAKE_SETTLE_MS` 0
(−0.4 s stopped only, but it guards the last ball reaching the transfer).

## Part 2: what I changed, and what it gained in the simulator

Every number is from `tools/autosim`, running the real auto code. Per-change rows were measured when that change
went in. The last two tables are the finished package against the code you sent.

| Finding | Change | Where | What the simulator says |
|---|---|---|---|
| 2 | Same-loop `sequential` / `parallel` / `race`: the next step starts in the loop the last one ended | `AutoCommands` (used everywhere in `AutoBlocks`) | HogRider 18.7 → 16.1 s moving, 22.4 → 19.9 s stopped; every auto 1-3 s faster |
| 2 (side effect) | A stop-to-shoot at the end of a leg turns while holding the leg's end, not where the robot has coasted to | `AutoBlocks.shootDuring` | Faster hand-offs exposed it: 16 verify runs stopped short of PARK. Now 0 |
| 3 | `capUntil` handles a straight 2-point leg, and falls back to the uncapped leg if it still can't cap | `AutoPaths.capUntil`, `shootDuring` | The crash case runs; 0 errors in 726 stress runs |
| 4 | The hold at the end of a leg uses the path's real end heading | `AutoCommands.followLeg` | No 25 deg swing at the far FLOWER |
| 1, lead 1 | Extras (camera, retries) only spend time the rest of the plan doesn't need, checked on the match clock; time checks measured from the start of each piece, worst case, full middle included | `AutoBlocks.plan/spareMs`, `Routine.rest(...)`, `pick.py`, `search.py`, `emit_routines.py` | Delay suite: not parked 28 → 0, over 30 s 9 → 0, unfinished 1 → 0, POLLEN left 126 → 103, GARDEN skipped 19 → 6 |
| new | Brake before the next leg if the robot would coast into a wall after a camera grab; a re-planned leg doesn't set off toward a close wall | `AutoBlocks.brakeNearWall`, `AutoPaths.travel` | Wall hit after a camera grab by the alliance FLOWER: 24 → 5 in/s |
| new | Pushed more than 8 in. off a FLOWER's line while the dropdown goes down: line up again before creeping in | `AutoBlocks.backOnLine` | Shove suite: 3 retries (about 2 s each) → 0 |
| 7, lead 2 | The count check's wait counts from the end of the pickup drive, so it overlaps the dropdown going up | `AutoBlocks.countDecides` | With lead 3: short pickups 0.2 s faster per auto |
| 9, lead 3 | The camera look counts from the back-off start; the middle's look runs during the line-up | `AutoBlocks.cameraCleanup/looseIntake` | 0.2 s per look |
| 10, 11, lead 4 | Sim: shoot time split, per-volley waits, every step label seen, a real turret/flywheel model | `FastSim`, stubs, `verify.sh` (`SIM_OPTS`) | Tooling |
| 8, lead 4 | Turret pre-aim: in a turn of more than 20 deg the turret goes where the CELL will be when the turn ends | `AutoBlocks.preAimTurret` | Real model: -1.6 s over the 14 stop-to-shoot autos (turret waits 3.0 s → 0); neutral moving |
| 6, lead 5 | Preload self-scale of the current count | `IntakeBallCounter`, `IntakeCountConstants`, `AutoBlocks` | Miscal suite: miscounted volleys 124 → 0, POLLEN lost 61 → 0, loads held 6 → 0, not parked 4 → 0. Same result as a perfect calibration |
| 5 | Not "empty" while a ball is still coming in (current already 1/4 ball above empty) | `IntakeBallCounter.ballArriving`, `AutoBlocks.knownEmpty` | Middle suite: POLLEN left 11 → 3 |
| new | Out of time for PARK and can't shoot from where it is: head for PARK anyway instead of stopping | `AutoBlocks.toPark` | Delayed HogRider + camera no longer ends 84 in. from PARK |

**Every auto, red, camera off/on, shooting on the move / stopping** (`verify.sh`; baseline → now; the last column
is the same build with `SIM_OPTS=-Dshooter=real`):

| Routine | moving | moving + camera | stopped | stopped + camera | real shooter (mov / stop) |
|---|---|---|---|---|---|
| `HOG_RIDER` | 18.7 → **16.1** | 22.4 → **19.2** | 22.4 → **19.9** | 27.1 → **24.2** | 16.1 / 20.0 |
| `GDN_SF_AF` | 16.8 → **14.7** | 17.0 → **14.7** | 19.7 → **17.5** | 22.1 → **17.5** | 14.7 / 17.7 |
| `AF_SF_MID` | 16.1 → **14.0** | 18.8 → **16.6** | 19.1 → **17.3** | 22.8 → **20.5** | 14.0 / 17.3 |
| `GDN_SF_MID` | 16.5 → **14.5** | 17.0 → **14.9** | 18.4 → **16.6** | 19.8 → **17.5** | 14.4 / 16.7 |
| `AF_SF` | 11.1 → **9.5** | 13.5 → **11.7** | 14.2 → **12.8** | 16.8 → **15.2** | 9.5 / 12.9 |
| `GDN_SF` | 11.5 → **10.0** | 11.6 → **10.0** | 13.6 → **12.2** | 13.7 → **12.2** | 9.9 / 12.2 |
| `SF_MID` | 12.1 → **10.8** | 12.6 → **11.2** | 13.3 → **11.8** | 14.5 → **12.7** | 10.6 / 11.8 |
| `AF_MID` | 12.9 → **12.0** | 15.1 → **14.1** | 14.4 → **13.0** | 17.2 → **15.3** | 12.1 / 12.9 |
| `GDN_MID` | 13.2 → **12.5** | 13.7 → **12.5** | 13.9 → **12.4** | 15.0 → **13.3** | 12.5 / 12.4 |
| `AF_ONLY` | 6.0 → **5.2** | 8.3 → **7.4** | 7.9 → **6.9** | 10.2 → **9.1** | 5.3 / 6.8 |
| `GDN_ONLY` | 6.3 → **5.7** | 6.4 → **5.7** | 7.4 → **6.3** | 7.4 → **6.3** | 5.6 / 6.3 |
| `SF_ONLY` | 7.1 → **6.3** | 7.2 → **6.3** | 8.4 → **7.3** | 8.4 → **7.3** | 6.1 / 7.3 |
| `MID_ONLY` | 9.9 → **9.4** | 10.4 → **9.5** | 11.1 → **10.6** | 12.4 → **11.3** | 9.3 / 10.5 |
| `PRELOAD_PARK` | 2.9 → **2.6** | 2.9 → **2.6** | 4.1 → **3.8** | 4.1 → **3.8** | 2.6 / 3.7 |
| sum of 14 | 161.1 → **143.3** | 176.9 → **156.4** | 187.9 → **168.4** | 211.5 → **186.2** | |

`verify.sh` (112 runs) and `SIM_OPTS=-Dshooter=real ./verify.sh` (112 runs) both finish and park every run, with 0
off-side feed loops, 0 loads held, 0 miscounted volleys, and a worst wall hit of 19 in/s.

**Stress suites** (726 runs; baseline → now):

| Suite | Runs | Mean time | Latest finish | Not parked | POLLEN left | Other |
|---|---|---|---|---|---|---|
| Every auto (verify) | 112 | 13.17 → 11.68 s | 27.1 → 24.2 s | 0 → 0 | 0 → 0 | |
| Every pickup misses 1-2 | 96 | 18.03 → 16.03 s | 30.2 → 28.1 s | 3 → 0 | 18 → 6 | GARDEN skipped 2 → 0 |
| One pickup misses 1-2 | 80 | 16.96 → 14.77 s | 25.5 → 21.6 s | 0 → 0 | 0 → 0 | |
| Shoved mid-auto | 84 | 12.71 → 11.44 s | 23.4 → 20.8 s | 0 → 0 | 0 → 4 | worst wall hit 37 → 21 in/s (all changes together); the 4 are the one run in Part 4 |
| Start delay 0 / 4 / 8 / 10 s, with and without short pickups | 160 | 24.73 → 23.24 s | 32.5 → 28.9 s | 28 → 0 | 126 → 103 | unfinished 1 → 0, GARDEN skipped 19 → 6 |
| Current miscalibrated (offset ±0.4 A, step 0.75-1.3x) | 96 | 19.11 → 17.27 s | 27.8 → 26.1 s | 4 → 0 | 61 → 0 | miscounted volleys 124 → 0, loads held 6 → 0 |
| 1, 2 or 4 POLLEN in the middle | 42 | 15.52 → 13.99 s | 24.0 → 21.5 s | 0 → 0 | 11 → 3 | |
| Current count off (camera or plan only) | 56 | 13.64 → 12.18 s | 28.8 → 26.6 s | 0 → 0 | 0 → 0 | |

Five runs now end holding a load they couldn't shoot in time (1 short, 1 shove, 3 delay; 0 before). Four of them
used to end 77 in. from PARK and now park; none has more POLLEN left than before.

## Part 3: your leads, one by one

1. **Spare time ignores extras.** Fixed (finding 1). `spare(...)` and its running budget are gone. After each pickup the
   match clock is compared with `rest(...)`: the time the simulator says the rest of the plan needs from there, plus
   1 s. So a start delay, an earlier retry or a camera grab all leave less for the next extra. The generator now
   measures the time checks from the start of each piece, with the volley before it, and takes the worst case,
   including a full middle. Stop-to-shoot gets a third, smaller value for when the robot is known to be empty there.
   Result: see the delay row in Part 2.
2. **The count check costs 0.1-0.4 s.** Its wait now counts from when the pickup drive ended, not from when the step
   starts, so it overlaps the dropdown going up (finding 7). A full pickup still doesn't wait at all. What's left on
   HogRider is 0.2 s moving and 0.6 s stopped; of the 0.6 s, 0.4 s is the 0.2 s settle before each standing volley,
   which guards the last ball reaching the transfer, so I left it.
3. **The camera look costs 1-1.3 s.** The 0.3 s look now counts from the start of the back-off: the camera watches
   the floor all the way back, so at the look point it only waits 0.1 s for fresh frames (finding 9). That saves
   0.2 s per look (in the trace, back-off plus look takes 0.7 s instead of 0.9 s). The middle's look runs during the
   line-up, plus 0.1 s of fresh frames once lined up. A look only happens after a short pickup with the camera on, because a count of 4 skips it, so over
   whole autos this is worth 0.1-0.3 s.
4. **Splitting the "shoot" time.** Done in the simulator (findings 10, 11): the `time:` line splits the shoot time
   into waiting for the turret, the flywheel, anything else, the feed itself and the rest of the leg after the volley,
   and the `POLLEN:` line gives each volley's waits. The default stand-ins make turret and flywheel waits zero by
   construction, so `-Dshooter=real` now models the turret slew and the flywheel (spin-up, recovery, coast). HogRider,
   moving, real model: turret 0.58 s, flywheel 0.50 s (only the preload, spinning up from zero), other 0.22 s,
   feed 1.2 s (4 x 0.3). Stopped: turret 0, flywheel 0.54 s, feed 1.2 s. The up CELL's half wasn't a cost: no volley
   waited for it in the default autos.
   - The turret wait came from legs that start with a big turn (finding 8). The turret chased a CELL swinging past
     faster than it can slew. It now turns ahead to where the CELL will be once the turn ends (`PRE_AIM_TURRET`):
     -1.6 s over the 14 stop-to-shoot autos with the real model (turret waits 3.0 s → 0), neutral when shooting on
     the move.
   - Easing the heading in on aiming legs so the robot drives while it turns (the fix I proposed for finding 8) made
     every auto 0.1-0.5 s slower. See Part 4.
5. **The current count against a bad calibration.** Fixed with a self-scale (finding 6). At the start the rollers
   run for up to 0.6 s with the 4 preloaded POLLEN in, while the flywheel spins up, so it costs no time. With the
   self-zero after the preload volley, that gives today's per-ball step. With each ball drawing 25 % less or 30 %
   more than calibrated, every auto now runs exactly as with a perfect calibration: same times, same retries, no ball
   lost. While it measures, the count stays 4, so a wrong scale can't produce a wrong count.
6. **Robot-only questions** (the dropdown loading the rollers, the current read every loop, 4 per FLOWER): the sim
   can't answer these. They're tests 2, 7 and 8 in Part 5, with what to change for each answer.
7. **Drive speed isn't the limit.** Agreed. HogRider moving spends 7.1 s driving, 5.8 s in pickups (creeping onto the
   FLOWERs and the floor-intake speed), 2.4 s shooting (feeds and waits), 0.6 s turning and 0.2 s counting.
   Stopped, it spends 3.6 s turning (facing the HIVE, turning back, lining up). What I did about turning, lining up
   and aiming:
   - Ivy loops between steps: -2.6 s on HogRider.
   - Turret pre-aim (lead 4).
   - Held line-up and leg-end headings (finding 4, and the PARK fix).
   - Tried and dropped: driving while turning, and turning only part way to face the HIVE (Part 4).

   The biggest levers left are both robot questions: a faster floor intake (finding 12: 50 in/s would save about
   0.6 s on HogRider if the rollers still grab), and keeping shoot-on-the-move ON in matches (3.8 s faster than
   stopping on HogRider): practise with it, so the drive team trusts it.

## Part 4: tried and dropped, and what's left

- **Easing the heading in on aiming legs** (finding 8). Aiming legs start by turning in place, up to 180 deg in
  about 0.8 s. I made the heading ease from where the robot points over the first 20-70 % of the leg, so it drives
  while turning. Every share was slower: sum over 14 autos 143.3 → 144.6-148.1 s moving, and the turret had to swing
  to 80 deg. A mecanum robot that turns while it drives splits its power between the two for the whole leg, so a
  short spin first is cheaper. Reverted.
- **Turning only part way to face the HIVE** for a standing volley (keeping the CELL 30-60 deg off the front instead
  of dead ahead). At most 0.1 s per auto, and slower at 45 deg with the camera: Pedro's turn time is mostly speeding
  up and settling, not degrees. It would also shoot near the turret's limits before they're measured. Reverted.
- **A brake inside the camera grab** (`PollenCommands`): `Groups.loop(...).until(...)` interrupts its child, so the
  brake never ran. It's a separate step after the grab instead (`brakeNearWall`).
- **Checking position at every line-up** after a shove: it cost time in normal runs. Now it only lines up again when
  the robot is more than 8 in. off the line (`backOnLine`).
- **A second, independent read of the diff** (a reviewer that hadn't seen my reasoning) found no crash, freeze or
  wrong-half shot, and four logic problems, all fixed:
  - **A stale preload reading could set the scale.** If the first self-zero after the preload was rejected, a later
    one, paired with a start-of-auto reading, could take on drift. Now the preload reading only pairs with the first
    empty reading.
  - **A stop-to-shoot after a pinned leg pushed back.** It turned while holding the leg's end even when the stall
    guard had ended the leg short, pushing back into whatever pinned the robot. It now holds the leg's end only
    within 6 in. of it (`LEG_END_HOLD_IN`).
  - **The middle's look could decide on a mid-turn frame** if lining up took longer than the look. It now looks for
    0.1 s more once lined up, as the other looks do.
  - **A leg that couldn't be slowed** for a moving volley (a re-planned straight leg) crossed the middle holding
    its load. It now shoots standing first.
- **Left alone:**
  - The GARDEN approach still touches the red wall at 17-19 in/s (finding 13).
  - A shove at exactly the wrong moment on the leg to PARK can push the robot across the middle before its last
    volley. It then parks holding 4 POLLEN (1 of 84 shove runs). Going back across to shoot would need a new step,
    and it's rare.
  - The floor-intake speed is a robot question (finding 12).
  - The three small tunings in Part 1.

## Part 5: what to test on the real robot

In this order. Each test says what to watch and what to change if it's wrong. Run them with telemetry open
("POLLEN on board", the step label, loop time).

### 1. Before any full auto (bench / Path test)

1. **Loop time.** Run Path test and note the loop time on telemetry. The sim runs a 20 ms loop. The same-loop
   hand-offs (finding 2) save one loop per step on any loop time, but every time check in `Routine.java` assumes
   ~20 ms. If the robot runs 30-40 ms, the autos will be slower than the sim says: time them (test 6).
2. **Reading the intake current every loop** (lead 6b). With `AMPS_WITH_BALLS` calibrated, `AutoBlocks.update`
   calls `readCurrentA()` every loop while intaking. An Expansion/Control Hub current read is a separate LynxCommand
   (~2-3 ms each). Compare loop time with the intake running vs stopped, auto vs Path test. If it adds more than
   ~5 ms, read it every 2nd loop (the counter's filter takes NaN for "not read").
3. **Turret pre-aim.** Push the robot by hand through a 180 deg turn while the turret tracks (Path test or the
   Turret Tracking Test with `AutoBlocks.PRE_AIM_TURRET` on): during a turn bigger than 20 deg the turret should
   swing to where the CELL will be once the turn ends, then go back to tracking. If it fights the turn or
   oscillates, set `PRE_AIM_TURRET = false` (it costs nothing in the moving autos; it saves ~0.1 s per
   stop-to-shoot auto in the sim).
4. **Turret slew and flywheel recovery.** The sim's `-Dshooter=real` model guesses a 0.6 s flywheel time constant,
   4 s coast and the turret's `SERVO_MAX_DEG_PER_SEC`. Log the turret angle and flywheel rpm during one volley and
   one 180 deg turn, then put the measured values into `stubs/.../Flywheel.java` (`TAU_SEC`, `COAST_TAU_SEC`) and
   rerun `./verify.sh -Dshooter=real` to see the real waits.

### 2. The intake current count

5. **Calibrate** `AMPS_WITH_BALLS` with the Intake Current Test (README). Nothing below works until it's done.
6. **Preload self-scale.** Load 4, start any auto, and watch "POLLEN on board": the `[zero ... A, step x...]` part
   should read `step x0.9`-`x1.1` on the battery you calibrated with. Then deliberately try a low battery: the step
   should change and the counts should still be right. Two things only the robot can answer:
   - With the preload in, do the 4 balls sit against the stopped transfer the same way they do after a pickup?
     If the preload is staged differently (e.g. one ball already in the flywheel), the 4-ball current is different
     and the scale is wrong. Check: preload 4, run the Intake Current Test, compare with `AMPS_WITH_BALLS[4]`. If it
     differs by more than ~0.1 A, set `AutoBlocks.MEASURE_PRELOAD_CURRENT = false`.
   - It runs the roller bed for up to 0.6 s with 4 on board at the start (G407 says don't control a 5th; the start
     tile has none, and it stops 24 in. from the start). Make sure your reading of G407 is OK with that.
7. **Dropdown loading the rollers** (lead 6a). During a FLOWER pickup, watch the filtered current while the
   dropdown presses into the FLOWER. Only the reading after the pickup is used, so a spike while pressing is fine;
   a high reading that stays after the dropdown is up is not (it would read 1 high: missed balls go unnoticed).
8. **4 per FLOWER** (lead 6c). Run each FLOWER pickup 10 times and log what the count and a person see. The time
   checks and the "4 = full, skip the camera look" rule assume a full FLOWER gives 4.
9. **The last ball of the middle sweep.** With 1-2 balls in the middle, check the volley after MID isn't skipped
   ("skip volley: intake current says empty" should only show when the middle really was empty).

### 3. Driving

10. **Wall brake after camera grabs.** With the camera on, put a ball 10-14 in. from the red wall near the alliance
    FLOWER. After the grab the robot should brake ("brake" step) and not hit the wall faster than ~15 in/s.
    `BRAKE_NEAR_WALL_IN` / `BRAKE_SPEED` / `BRAKE_MS` tune it.
11. **The GARDEN approach** (finding 13). The sim still touches the red wall at 17-18 in/s at the GARDEN. Watch for
    odometry jumps or POLLEN shaken out there; if so, move `GARDEN_GRAB` out another inch.
12. **Shove recovery.** Push the robot ~8 in. sideways while the dropdown is going down at a FLOWER: it should show
    "pushed: back on the line" and line up again before creeping in.
13. **Floor intake speed** (finding 12). Try `FLOOR_INTAKE_SPEED` 45-50 in/s on the GARDEN and the middle: if the
    rollers still grab every ball, it saves ~0.6 s on HogRider.
14. **Camera look.** The look now waits 0.3 s from the start of the back-off (and at least 0.1 s at the look
    point). Check the POLLEN camera delivers at least 2 fresh frames in that 0.1 s (frame rate on telemetry). If it
    misses balls beside a FLOWER, raise `CAMERA_LOOK_MIN_MS`.

### 4. Full autos

15. **Time HogRider** both shooting modes against the sim (16.1 s moving, 19.9 s stopped; 19.2 / 24.2 s with the
    camera). More than ~1 s off: fix `SimLoc` in FastSim and rerun `run.sh`, which redoes every time check.
16. **A start delay.** Run HogRider with an 8 s delay: it should still park (the extras now use only the time the
    rest of the plan doesn't need).
17. **`TIP_AT`.** Count how many elements tip the real HIVE. The autos marked "works whatever it takes to tip" don't
    care; the rest assume 7.
