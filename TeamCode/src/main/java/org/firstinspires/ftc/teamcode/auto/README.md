# BIOBUZZ auto (16169 Banana Box)

**The default is now the simple auto** (`SIMPLE_HOG_RIDER`, `SimpleHogRider.java`, 2026-12-18: the modular autos' features
made them unreliable). Its `build` is the whole auto, top to bottom, the same every run:

1. Straight ahead to the tuned spot (36 in. from the near CELL's lip), stop, shoot the preload
2. Alliance FLOWER
3. Back out and round to `FAR_SPOT` (48.4, 114.2) in one path without turning, stop, shoot (26.7 in. from the far CELL's
   lip, the turret 110 deg to the left; 36 there would put the robot in the far FLOWER)
4. Turn 90 deg, far FLOWER
5. Straight back to `FAR_SPOT`, turn 90 deg back, shoot
6. PARK on the LOADING ZONE's corner nearest the far wall, leaving ~19 of its 23 in. for the partner

No path slows down partway, and nothing is retried or checked. Two things are still decided on the way: the FLOWER pickup
(`AutoBlocks.flowerIntake`, as tuned) is skipped if the robot isn't lined up with it, and with `PARK_BY_SEC` (2.0) left
the robot parks. A missed preload isn't noticed. "Shoot on the move" and "HIVE tip check" don't apply to it. It has not
been run in the simulator. The rest of this page is about the other autos, still in the init menu.

**Every shot distance is from the turret pivot to the raised CELL's LIP** (2026-12-18), 18.58 in. from the HIVE's center
(`TurretConstants.RAISED_CELL_REACH`). It was 8.8, a point inside the CELL, so distances and tuned-spot positions written
below before that date are 9.8 in. off: "36 in." was really about 26.

**Red Auto** and **Blue Auto** run the same code. During init, gamepad 1 picks:

| Line | D-pad left/right changes |
|---|---|
| Auto type | MODULAR (default) = the routine on the next line, planned by `AutoBlocks.plan()`. NON-MODULAR = the fixed HogRider (`HOG_RIDER_FIXED`, below): the same every run, odometry only. Both stay until the team picks one. The OpModes **Red Auto Non-Modular** / **Blue Auto Non-Modular** always run the non-modular one, whatever this line says; the init header says which type will run |
| Routine | HogRider (default) and the 10 other autos below, plus Path test |
| Start delay | 0-15 s in 0.5 s steps (to stay out of a partner's way) |
| Paths only | ON = drive the routine's paths, turns and waits and nothing else: no intake, dropdown, flywheel, turret, feeding, FLOWER hold, count checks, retries or camera grabs, and volleys are skipped without waiting. The robot makes the same decisions as in a match, so it drives the same legs. Load no POLLEN. The Driver Station says PATHS ONLY on the routine line |
| Pause at each point | Paths only: stop and hold this long (0-10 s, 0.5 s steps) at the end of every path, so you can check the robot really is at the point the code drove it to. Telemetry's PAUSED line shows the point, where Pedro thinks the robot is, and the time left. Turn the Driver Station's 30 s auto timer off: with pauses the routine runs past 30 s, and Paths only never skips a path for time |
| Shooting | ON = the real auto. OFF = **test mode**: drives and picks up exactly as it would, but never spins the flywheel, turns the turret or feeds; each volley is skipped (it waits the feed time, `FEED_ALL_SEC`, so the timing stays close). Load no POLLEN, and stock only the first pickup (it can't empty itself, so a second full pickup would leave it holding 8). The Driver Station says SHOOTING OFF on the routine line |
| Shoot on the move | OFF (default) = stop, then shoot. ON = shoot while driving the next leg, with the turret leading for the robot's speed (TurretConstants.LEAD_MOVING_SHOTS). Always into the up CELL, from its side. OFF by default since the KilowattSim test (2026-12-08): moving volleys missed about a third; turn it on once moving shots go in on the field |
| HIVE tip check | OFF (default) = trust the count, as before. ON = after a volley that should TIP the HIVE, the turret camera checks it did; if it didn't, the robot shoots that CELL again before moving on (see *Checking each TIP* below). Only matters with Shooting ON, and only with `AutoBlocks.CAMERA_SETS_RAISED` on (off: the camera decides nothing in auto) |

D-pad up/down moves between lines. Choices are remembered until the Robot Controller app restarts.

## Where to put the robot (every auto)

Same start for every auto, set by two hard edges so it lands in the same spot every match:

| Alliance | TILE | How |
|---|---|---|
| Red  | column C, on the audience wall | back bumper against the audience wall, left side on the B/C seam, facing the far wall |
| Blue | column D, on the far wall      | back bumper against the far wall, left side on the D/E seam, facing the audience |

Columns A-C are red's side and D-F blue's (manual G304); the B/C seam is 48 in. from the red wall (the start was one TILE further from the HIVE, on the A/B seam, until 2026-12-12). 4 POLLEN
preloaded. `FieldPoses.START` is worked out from the robot's measurements in `RobotShape` (from the CAD: the center
of the wheels is 6.79 in. from the left bumper and 6.96 in. from the back one, so START is (54.79, 6.96)): **tape-measure
the robot and correct them if it differs**, or every path is off by the difference. The init screen shows the same
words.

Put the left side **on the seam line itself** (the middle of the TILEs' interlocking tabs). The real field is a little
smaller than Pedro's 144 in. (FIRST's field CAD: 141.2 in., TILEs 23.53 in.), so that seam is really 47.1 in. from the
red wall, not 48: everything the robot does is measured from where it starts, so that only matters next to a wall,
and the code allows for it where it does (below). Starting at the near edge of the tabs instead moves every path about
0.4 in. toward the red wall.

**Odometry only: in auto the camera decides nothing** (`TurretConstants.CAMERA_CORRECTION`, off, 2026-12-16, for
every OpMode, and `AutoBlocks.CAMERA_SETS_RAISED`, off, 2026-12-17, for auto). The camera used to correct the turret's aim and, a little at a time, the robot's pose from where it saw
the HIVE, so the paths followed what it saw and the same auto drove differently each run (at the first FLOWER it once
slid left instead of going in, the next time it went in further left). Now nothing it sees moves the aim or the pose:
the turret aims from the Pinpoint's pose at where the HIVE really is in the robot's own coordinates
(`TurretConstants.HIVE_CENTER_X / Y` = `FieldPoses.HIVE_CENTER_X / Y` = (71.5, 70.6): the real field's center from where
the robot started, not (72, 72)), and in TeleOp the camera still says which CELL is up. In auto it doesn't (`AutoBlocks.CAMERA_SETS_RAISED`, off,
2026-12-17): the plan's count decides, so a missed TIP's retry and the HIVE tip check never fire. With it on, the
camera seeing the near CELL still up after the preload (a miss or a misread), once the robot faced the HIVE after the
alliance FLOWER, made HogRider skip the far volley and drive `SCORING_FLOWER_TO_TUNED_SHOT` down the middle to shoot it
again, then back to the far FLOWER. The tuned spot is measured from the same center. TeleOp works the same way. Auto's own
`AutoBlocks.CAMERA_CORRECTS` did this for auto only that day and was folded into the TurretConstants switch. On: as
before (with `CORRECT_POSE` also moving the pose). Start the robot square on its spot: everything follows from it now.

**The real field's far wall** (`FieldPoses.FIELD_IN`, 141.2). The robot's y is true from the wall it starts against (the
audience wall for red, the far wall for blue), so the wall across from it is at 141.2, not 144. The far FLOWER's stop
(`wedgeToWall`) uses that: with 144 the dropdown went in to 0.2 in. from the real wall, 2 in. deeper than at the
alliance FLOWER (2026-12-15).

## Counting POLLEN: by the plan

**The intake-current count is gone** (removed 2026-12-16, the team: "we do not want that now"; `IntakeBallCounter`,
`IntakeCountConstants` and the Intake Current Test are deleted). The auto counts by the plan: the preload is 4, every
pickup gives its load (a FLOWER or the GARDEN 4), every volley shoots what it holds (one that fed too short keeps the
rest, `kept`). G407: after a full pickup the intake stops until the next volley (`fullByPlan`; at a FLOWER only once the
robot has backed out, `FLOWER_INTAKE_AFTER_SEC`). Nothing runs the roller bed at START or after a volley, a short
pickup is never taken again, and the FLOWER hold always takes its `FLOWER_HOLD_SEC`. The POLLEN camera (below) is the
only other count, and it is off.

## The POLLEN camera option

With it ON, the front camera (the one looking down at the floor) also counts the POLLEN in the robot. A volley
empties the robot, so "on board" is just what went in since the last volley:

- **Counting** (`subsystems/pollen/PollenMap`): the map remembers every floor POLLEN the camera has seen. The last
  12.6 in. in front of the robot is blind, so a ball can't be watched going in. Instead, when the robot drives up to
  where a remembered ball was with the intake running (it's at the rollers, `INTAKE_MOUTH_IN`), that ball counts.
- **FLOWER POLLEN** sits off the floor, so the camera can't see it go in. A FLOWER counts as 4, minus any new ball the
  camera sees on the floor around it afterward (knocked off). The **GARDEN** counts as 4 minus any ball still sitting
  there afterward. If the camera saw more go in than that, the camera wins.
- **Using the count:** the intake stops once the count reaches 4 (G407), wherever the robot is. After a FLOWER or the
  GARDEN it backs off 16 in. so the camera can see the floor beside the spot, recounts, and goes back for
  left-behind or knocked-off POLLEN until it holds 4 (not ones against a wall). The next leg then starts from wherever
  that left the robot. Each volley tells the HIVE tracker how many POLLEN it really shot, so tip tracking stays right.
- **The middle:** the robot looks down the lane while it lines up (and for 0.1 s of fresh frames once lined up), and
  drives it at full speed if it sees no POLLEN.
- **The look** counts from when the back-off starts (the camera watches the floor the whole way back), so at the
  look point it only waits for 0.1 s of fresh frames (`CAMERA_LOOK_MIN_MS`), not 0.3 s.
- **Time:** looking, going back and retries only use AUTO time the rest of the plan doesn't need. After each
  pickup the match clock is checked against `rest(...)` in `Routine` (what the sim says the remaining pickups,
  volleys and PARK take, plus 1 s), so a start delay or an earlier retry leaves less for them. Driver Station
  telemetry shows "POLLEN on board".

What it can get wrong:
- A ball the camera never saw isn't counted. One example: a ball already inside the blind patch when the robot
  turned toward it.
- A floor ball near a FLOWER that it hadn't seen before the pickup counts as knocked off. The count then reads one
  low, so the robot may go back for that ball with 4 already on board.
- With 4 on board it keeps driving with the intake off, so POLLEN still in its path gets pushed. Check the G407
  wording on herding.

Every option works with every auto and both alliances.

## The autos

Each auto is named by how many HIVE tips it makes, then where it goes in order (AF alliance FLOWER, SF far FLOWER,
GDN GARDEN). A .5 means the up CELL is at least half way to the next tip when AUTO ends. **No middle sweep** (the team,
2026-12-16): the autos through the middle (`AF_SF_MID_GDN`, `AF_SF_MID`, `GDN_SF_MID`, `SF_MID`, `AF_MID`, `GDN_MID`)
left the menu, a refill after a missed TIP never goes there, and the Path test skips its legs. Times are from the simulator (the real auto code,
see `tools/autosim`): time the real robot.

| Name (init menu) | Routine | Where it goes | Shooting on the move | Stop to shoot (default) |
|---|---|---|---|---|
| 2 tips: AF > SF (HogRider) | `HOG_RIDER` | alliance FLOWER → far FLOWER → PARK (no GARDEN since 2026-12-17; the same as `AF_SF`) | 15.3 s | 16.2 s |
| 2 tips, NON-MODULAR: GDN backup > AF > SF (Auto type NON-MODULAR) | `HOG_RIDER_FIXED` | GARDEN → alliance FLOWER → far FLOWER, one fixed list (always stops to shoot) | 27.3 s | 27.3 s |
| 2 tips: AF > SF | `AF_SF` | alliance FLOWER → far FLOWER | 15.3 s | 16.2 s |
| 2 tips: GDN > SF | `GDN_SF` | GARDEN → far FLOWER | 15.4 s | 17.0 s |
| 1.5 tips: SF | `SF_ONLY` | far FLOWER | 9.5 s | 9.5 s |
| 1 tip: preload, park | `PRELOAD_PARK` | shoots the preload, then parks | 4.7 s | 4.7 s |

Since 2026-12-13 a volley only goes from in front of the up CELL's opening (`HiveSide.SHOOT_MIN_FRONT_IN`,
`SHOOT_MAX_SIDE_DEG`): the alliance FLOWER only, the GARDEN only and the middle only had nowhere to shoot their
load on the way to PARK, so they left the menu.

**The modular autos, 2026-12-17** (the team compares them with the NON-MODULAR HogRider; nothing below changes that one,
and the sim runs it byte for byte as before). Later the same day the team turned the far tuned spot back OFF
(`FAR_TUNED_SHOTS = false`: the first FLOWER's load is shot on the way to the far FLOWER again) and made HogRider
AF > SF: it shoots the far FLOWER's load and parks, no GARDEN. The other changes below stay. Then (same evening) the
team asked for the far spot for the SECOND volley only (`SECOND_VOLLEY_FAR_TUNED`, on): the first pickup's load is shot
from `FAR_TUNED_SHOT` on the way to the next pickup; every other volley stays where it was (the preload from the tuned
spot, the far FLOWER's load backing out of it, then PARK). It needs `SECOND_VOLLEY_FAR_EXTRA_SEC` (2.5 s) spare over
what the plan still needs after that pickup, or it shoots on the way as before: in the sim HogRider uses the far spot
up to an 8 s start delay (parks at 20.5 s with none, was 19.3) and runs exactly as before from 8.5 s.

- **Far-CELL loads from the far tuned spot** (`FieldPoses.FAR_TUNED_SHOT`, `AutoBlocks.FAR_TUNED_SHOTS`): the tuned spot
  turned over to the other side of the HIVE, (54.79, 113.9) facing the audience, 36 in. from the far CELL's opening, so
  "the same position as the first shots, just on the other side". After the alliance FLOWER the robot backs out, drives
  there (`ALLIANCE_FLOWER_TO_FAR_TUNED_SHOT`, turning steadily from 180 to 270), stops on the spot and its heading, shoots,
  then goes to the far FLOWER (`FAR_TUNED_SHOT_TO_SCORING_FLOWER`). A far-CELL load on its way to PARK goes from there too.
  Not the far FLOWER's load in HogRider, which is on its way to the GARDEN (`FAR_TUNED_SHOT_BEFORE_GARDEN`, off): from
  the spot HogRider reached the GARDEN 2.2 s later and had no time left for the last volley in front of the HIVE. The
  far spot costs HogRider about 1 s (sim 29.2 s, was 28.2).
- **Every volley feeds** (`FEED_ANYWAY_AFTER_MS`, 1.5 s): one that still hasn't fed then feeds anyway, whatever the turret,
  flywheel and hood read, as long as the up CELL can be shot from where the robot is (as the non-modular one's
  `AIM_MAX_MS`). On the robot the second volley never fed; the robot kept its POLLEN, skipped the next pickups and
  turned between the far FLOWER and the HIVE.
- **No turn to a FLOWER it will skip**: holding a volley that didn't fire, it no longer turns to the FLOWER only to turn
  back to the HIVE.
- **PARK in time** (`PARK_IN_TIME`): once only the drive to PARK is left of AUTO, the robot stops whatever it is doing
  (never mid-volley) and parks; holding a load that would TIP the HIVE on the up CELL's half, it shoots that first.
- **Deeper at the far FLOWER** (`MODULAR_FAR_FLOWER_DEEPER_IN`, 1.0 in.: 0.5 in. from the real far wall); the alliance
  FLOWER is unchanged.
- **No pull back toward a FLOWER**: after backing out of a FLOWER the robot brakes to a stop and holds there
  (`LEAVE_FLOWER_BRAKE_MS`). Pedro used to hold the back-out's end point, which the robot had rolled past, and pulled it
  back toward the FLOWER while the dropdown came up ("raised the dropdown and went straight into the FLOWER").
- **The last volley at the tuned spot** isn't started with less than `TUNED_PARK_SEC` (4.0 s, was 4.5) left, and one
  that is already feeding finishes (it used to be cut off mid-feed).

**Exactly 36 in. from both tuned spots, and less battery-dependent (modular autos, 2026-12-17 evening).** The team:
"make sure the position is at 36 in on both sides and confirm that it can't be at anything else because sometimes
it's closer than 36 in which causes us to miss", and the auto ran "significantly" better on a full battery than after
2-3 runs. Nothing here changes the non-modular HogRider (byte for byte in the sim, at every battery level).

- **Both spots are 36 in. by geometry**: the turret pivot is 36.000 in. from the near CELL's opening at
  `TUNED_SHOT` and 36.000 in. from the far CELL's at `FAR_TUNED_SHOT` (the sim prints this on every run, and CI fails
  if either moves).
- **Why it was closer**: the robot drove up to the spot (toward the HIVE at both spots), rolled 1-1.5 in. past it,
  drove back until within 0.5 in. (still moving), and Pedro then held wherever it was: the sim had the preload fed
  from 35.4-35.8 in. and the far spot's volley from 35.7-36.0 (35.1 on a used battery). The sim's stand-in for the HIVE
  tracker also aimed at the old (72, 72) field center, 1.5 in. off where the robot aims, which hid it; it now uses
  the robot's own aim point.
- **Now (`AutoBlocks.SPOT_EXACT`, on)**: the drive to the spot hands over `SPOT_TAKEOVER_IN` (3 in.) out to a
  position controller that brakes the robot onto the spot (`ontoSpotExact`, damped in every direction) until it is
  within `SPOT_AT_IN` (0.25 in.) and under `SPOT_STILL_SPEED` (1 in/s); Pedro then holds the spot itself; the flywheel
  and hood are set from the shot table's 36 in. row itself; and the volley only starts feeding with the turret pivot
  within `SPOT_START_TOL_IN` (0.3 in.) of 36 in. from the up CELL and the robot still, and stops feeding if it is
  pushed more than `SPOT_SHOT_TOL_IN` (0.5 in.) off (starting again once it is back). Sim: every tuned-spot volley
  feeds from 35.9-36.2 in. at every battery level (35.1-36.0 before), and the preload fires at 1.0 s instead of 1.3 (HogRider parks
  at 20.3 s, was 20.5). The match log and the step line say "(from 36.0 in.)" when the feed starts.
- **The one way out** (`SPOT_GIVE_UP_MS`, 3 s): a robot still off the distance 3 s after the drive there ended
  (another robot holding it) shoots from where it is, holding still, at the table's settings for that distance, and
  the log says "NOT on the spot: from X in.". Keeping its 4 POLLEN instead would skip every pickup after (G407) and
  likely miss PARK. 0 = never.
- **Battery** (`AutoBlocks.DRIVE_BATTERY_BOOST`, on; `pedro/VoltageDrive`): Pedro 3.0.2 sends its drive powers
  straight to the motors, so on a used battery every path, hold and push (into a FLOWER, the shimmy, onto a tuned
  spot) was weaker. In the modular autos every drive power is now multiplied by `VoltageDrive.NOMINAL_VOLTAGE` (13.0
  V) / the battery's voltage when the battery is lower (at most `MAX_BOOST` 1.3), so a used battery drives like a
  13.0 V one. A battery at or above 13.0 V drives exactly as before. Full power can't be boosted, so a used battery
  is still a little slower on the straights (sim: 12.2 V parks 0.5 s later than 13.8 V). Telemetry and the match
  log show "battery 12.41 V, drive x1.048". Set `NOMINAL_VOLTAGE` to what that line reads on a full battery while
  the auto drives. The shooter already did this (`FlywheelConstants.NOMINAL_VOLTAGE`): its speed is the same on any
  battery, but between the balls of one burst it recovers at full power, and a used battery has less of it, so balls
  2-4 can still come out a little slower (the shot-drop telemetry shows it). The intake and transfer hold 5000 rpm
  on the hub's speed loop, close to what a bare motor can reach on a used battery under load: if "Intake A / B
  target / measured" shows them under target on a used battery, that is the battery.

**The tuned spot** (`FieldPoses.TUNED_SHOT`): straight ahead of the start, facing the far wall, 20.3 in. out
(54.79, 27.3), where the turret pivot is exactly 36 in. from the near CELL's opening (2026-12-16; 44 the day before), a
row of the shot table (`FlywheelConstants.TABLE_DISTANCE_IN` 24 / 36 / 44 / 60; `FieldPoses.TUNED_SHOT_DISTANCE_IN`
picks the row), measured to where the HIVE really is (below). Until 2026-12-15 it was 6 in. off the wall (52 in.,
between two rows).

- **The preload goes from there** (`AutoBlocks.FIRST_SHOT_TUNED`, on; stop-then-shoot only): the robot drives straight
  ahead to it (`START_TO_TUNED_SHOT`), slows to 15 in/s for the last 10 in., lets itself stop, waits until it has been
  still for 0.1 s, drives back onto the spot if it stopped more than 1 in. off it (`TUNED_AT_IN`, its own position
  control, 2026-12-16), holds there and shoots, then goes on to the first pickup from there (`TUNED_SHOT_TO_*`). From the
  wall (58 in. out) the preload wasn't accurate. In the sim it fires 1.14 s after START standing 1.1 in. past the spot
  (the shot table goes by the real distance); the flywheel's spin-up is most of that time, so driving in faster only
  lands it further past. Off: from the start, as before.
- **The last volley too** (`AutoBlocks.TUNED_LAST_SHOT`, on): when the last load is for the near CELL and there's time,
  the robot drives there, stops the same way, shoots, then parks: the autos ending at the GARDEN shot from its corner
  before, 43 deg to the side and 72 in. away.
- Legs `*_TO_TUNED_SHOT`, `TUNED_SHOT_TO_*` (LegGen), except `TUNED_SHOT_TO_SCORING_FLOWER`, drawn by hand round our
  side of the HIVE like `START_TO_SCORING_FLOWER`: routed, it went up the middle under our HIVE right after the
  preload's TIP and 8 in. over the middle line.

**Never through the middle** (`Router.KEEP_OUT_OF_MIDDLE`, 2026-12-16). Paths pass our side of the HIVE on the wall
side only: the lane under the HIVE, between its frame and the middle line, is kept for the middle sweep's own legs
(and a robot already in it). That goes for the generated legs (only `SCORING_FLOWER_TO_TUNED_SHOT` used the lane; it
now goes round by the red wall) and for every re-plan on the robot, which could pick the lane before.

Times are with the 1.0 s feed (`IntakeConstants.FEED_ALL_SEC`) since 2026-12-12: each volley feeds 0.7 s longer than
the 0.3 s it had before, which put HogRider from 16.1 to 18.3 s moving and 19.2 to 21.9 s stopping. The routines were
re-picked then; `pick.py` now also rules out an order that crosses the middle (G402) in either shooting mode, as CI
does (it had picked MID > SF orders whose stop-to-shoot runs crossed by 9.4 in.). Earlier, HogRider took 26-28 s and
got down to about 18.4 s; the same-loop hand-offs and the other changes below took 1-3 s off each auto (all 14: 161 to
143 s moving). Keeping the dropdown and corners off the FLOWERS and walls (the robot's real shape, from the CAD) and
the robot on our side of the middle (G402) put 0-2.5 s back (143 to 157 s). Times were with the intake current calibrated (removed since; the camera column is in the menu
page); uncalibrated, an auto with the middle is about 0.5 s slower because it still shoots after an empty middle.
Where the speed came from is the next section.

## What makes them fast (and safe)

- **The flywheel never stops in auto.** It holds the speed for the up CELL from START to the end, so a volley only
  waits for aim and the feed. There is no idle speed (`KEEP_FLYWHEEL_SPINNING` and `IDLE_RPM` were removed on
  2026-12-15): TeleOp holds the shot speed the whole match too.
- **The same feed as TeleOp.** Auto feeds for `IntakeConstants.FEED_ALL_SEC` (1.0 s), the burst the shot table is
  tuned with, and starts the flywheel's shot boost every time the feed starts. Until 2026-12-12 auto fed for its own
  0.3 s (`AutoBlocks.FEED_SEC`). A moving volley needs 1.55 s on the up CELL's half (0.2 s settle + 1.0 s feed +
  0.35 s margin), and the refills' standing volley is `STANDING_VOLLEY_SEC` (0.9 s) plus the feed. Lower
  `FEED_ALL_SEC` (TeleOp too) once a timed volley of 4 shows it can be shorter, then rerun `tools/autosim/run.sh`.
- **Done shooting before a FLOWER.** On a leg that starts on the up CELL's half and ends at a FLOWER's line-up point,
  a moving volley has to be over `AutoBlocks.VOLLEY_FLOWER_ROOM_IN` (12 in.) before the line-up point, so the robot
  turns from its aim heading on the move; the leg is slowed for it (or the robot shoots standing first), as for the
  middle. With the 1.0 s feed the preload volley on the way to the alliance FLOWER otherwise ran past the line-up point
  and the robot turned 111 deg next to the FLOWER.
- **Aim, then line up, while driving** (`Heading.aim`, `Aim`). While a volley is still to come the robot turns as far
  toward the next pickup's heading as the turret allows (the turret's own `TurretConstants.MIN/MAX_ANGLE_DEG`,
  +/-132, less `Aim.AIM_LAG_DEG` = 45 for the chassis lagging its heading: 87 off the up CELL); once the volley is out it turns the rest of the way on the move, so it rarely stops to turn. Near a
  wall the heading stays close to square so the robot's corners don't hit it.
- **No standing shots near the middle.** A volley must finish on the up CELL's half. If the leg crosses the middle too
  soon for that at full speed, the robot drives that first part just slow enough to finish the volley before it
  crosses (`AutoPaths.capUntil`), instead of stopping to shoot. Only if even 15 in/s is too fast does it stop first.
- **Feeding is gated on aim** (`AutoBlocks.gatedFeed`): if the robot is shoved mid-volley the feed pauses instead of
  sending POLLEN wide, and carries on when the aim is back.
- **No dead loops between steps** (`AutoCommands.sequential/parallel/race`). Ivy's groups start the next step one
  loop after the last one ends, and nested groups add more, about 8 loops (0.15 s) between a leg and the next
  line-up. Ours hand off in the same loop. This alone took 2.6 s off HogRider in the simulator.
- **The turret turns ahead of the robot** (`AutoBlocks.PRE_AIM_TURRET`): during a turn of more than 20 deg it goes
  to where the CELL will be when the turn ends, instead of chasing it, so the volley doesn't wait for the turret.
- **Paths made for the pickups** (`Router`, generated into `Leg.java`). Every travel leg backs straight out of the
  last pickup (after a FLOWER, a short straight back-out comes first so the robot can turn), arrives driving the way
  the next pickup goes, keeps 9 in. off the walls, 11.8 in. off our side of the HIVE frame and 17.7 in. off a FLOWER
  it passes, and doesn't drive fast into a wall. The dropdown goes down at the line-up point (see the next section).
- **Works from anywhere** (`AutoPaths.travel`, `AutoCommands.followLeg`). If the robot isn't on a leg when it starts,
  or gets pushed more than 10 in. off it, the leg is re-planned from where the robot really is. A robot pinned near
  the end of a leg counts as arrived. Tested in the simulator by shoving every auto 17 in. and 35 deg mid-run.
  Pushed more than 8 in. off a FLOWER's line while the dropdown goes down, it lines up again before creeping in.
- **Pinned by another robot** (see "Pinned" below): it waits and tries again instead of giving up, and it never
  creeps into a pickup crooked or turns inside a FLOWER's zone.
- **No fast wall hits after a camera grab** (`brakeNearWall`, `AutoPaths.travel`): if the robot would coast into a
  wall it brakes first, and a re-planned leg doesn't set off toward a wall it is close to.
- **Shorter middle sweep.** Loose POLLEN comes from the HIVE spilling under itself (y 50-91), so the sweep covers y 112
  down to 32 and keeps going into the next leg, instead of wall to wall.

**A shooter that won't read ready.** A volley waits for the turret on target and the flywheel ready (within
`READY_TOLERANCE_RPM`, 50 rpm, for 0.1 s, and the hood within 1 deg). One that never got there used to time out after
3 s and keep the POLLEN, and the auto then skipped every pickup so it would never hold more than 4 (G407): it drove
the paths with no dropdown and no intake. That is what the field test of 2026-12-12 with shooting on looked like. Now,
after `FORCE_FIRE_AFTER_MS` (1.2 s), it fires anyway if the shooter is close: the flywheel within 6% of its target
(`FORCE_RPM_SHARE`), the hood within 4 deg, and the turret tracking the up CELL inside Ethan's `MIN/MAX_ANGLE_DEG`
travel (`Turret.reachable`) within `FORCE_TURRET_DEG` (5 deg) of it. On target by his rule (`Turret.isOnTarget`,
`ON_TARGET_TOLERANCE_DEG` 2 deg) with the flywheel ready, it fires at once. 2026-12-15: asking for his 2 deg here too,
the volley after the first FLOWER never fired on the robot, so it still held 4 and skipped the far FLOWER for the
GARDEN. Before that the turret was let off to 6 deg of whatever it was told, which while auto's pre-aim held a fixed
angle mid-turn wasn't the CELL; pre-aim is now off while a volley aims and feeds, and a fixed angle never counts. The step line then says
`(close enough: flywheel 3420 / 3600 rpm)`, and a volley that still doesn't fire says why (`volley didn't fire (...;
flywheel 0 / 3600 rpm)`). If you see `close enough` often, the flywheel's KV / KP or the hood feedback needs tuning:
it costs 1.2 s a volley. A dead flywheel (0 rpm) still doesn't fire, and then the pickups are still skipped. In the
simulator (`-Dfault=offspeed`: the wheel settles 3% under its target) every auto with stop-then-shoot (the default)
passes; with the realistic shooter model (`-Dshooter=real`) 60 fewer runs fail (36 of 46 fixed, and 24 with a 15 s
start delay). What's left is with shoot on the move: the preload volley, which can't know the shooter is slow, can
still be firing when the robot reaches the alliance FLOWER. Once a volley has had to fire that way, the last pickup's time check adds 1.2 s for each of the two volleys
still to come (`forcedExtra`): in the sim with the flywheel 3% slow, HogRider took the GARDEN anyway and ended 95 in.
from PARK; now it skips the GARDEN and parks.

**Feeding through the flywheel's dip** (`FEED_THROUGH_DIP`, 2026-12-14). Once a volley starts feeding it keeps
feeding while the flywheel slows after each POLLEN, as TeleOp's one boosted burst does; only a lost aim pauses it
(the turret no longer tracking, or the CELL outside its `MIN/MAX_ANGLE_DEG` travel).
Before, every dip past the ready tolerance paused the feed, so on the robot a volley stuttered (4-5 s at the start of
IMG_4085 / IMG_4086), could hit the 3 s timeout with less than 80% of its feed done, and counted as not fired. The
auto then believed it still held POLLEN and skipped the far FLOWER (G407 guard): the "won't go to the second FLOWER"
runs. **At the tuned spot** a volley isn't started once only `TUNED_PARK_SEC` (4.0 s) are left (one already feeding
finishes), and the robot then drives to PARK with no more volleys (before, a volley that didn't fire there was tried
again and the robot sat there to the end).

**Pinned.** Another robot holding ours still (the stall guard sees no movement for 0.7 s):

- **On a travel leg** (`AutoCommands.followLeg`): it holds still for `PIN_RETRY_MS` (0.4 s), not pushing into what
  pins it, then tries the leg again from where it is, for up to `AutoBlocks.PIN_TRY_SEC` (3 s); then it gives up on
  the leg as before. Only when pinned more than 10 in. short of the end (`PIN_RETRY_FAR_IN`; closer, the pickup lines
  up from there). A leg to PARK tries from 3 in. short and keeps trying until the last 0.25 s of AUTO.
- **Lining up for a pickup** (`lineUp`, `backOnLine`, `ifLinedUp`): it only creeps in within 8 in. of the pickup's
  line and 15 deg of its heading (`ENTRY_MAX_DEG`), with the dropdown down for a FLOWER. Off the line, it holds on the
  line until it gets there, allowing for a pin (`LINE_UP_PIN_MS`); more than 24 in. away (`LINE_UP_FAR_IN`), it
  doesn't drive straight at it at all. Not lined up in the end: it skips that pickup (no retry goes back for it) and
  carries on, knowing it is empty.
- **At a FLOWER** (`leaveFlower`, `turnInPlace`): it tries to back out of the FLOWER's zone up to 4 times, and never
  turns while still in the zone; a volley that needed that turn waits for the next leg.
- **A stop-to-shoot volley held** because the turn to face the HIVE couldn't finish (`turnAndShoot`): it tries the
  turn and the volley twice more while AUTO has 2 s plus PARK's time check left.

What that fixed in the simulator (every auto, red, both shooting modes, pinned for 2 s starting at each of 14 times
from 1 to 20.5 s, `tools/autosim/pinsweep.sh`): 103 of 392 runs failed before (88 never parked, 18 ended holding a
load, 13 passed or turned against a FLOWER, 2 under the HIVE after a TIP), 0 now. Pinned for 2.5 s at 5 s
(`sweep.sh pin`, both alliances): 44 of 112 failed before, 0 now. The runs without a pin are the same as before.
A creep started off its line ends with the robot beside the FLOWER, against the wall, the POLLEN still on it. The
field test of 2026-12-12 (no robot pinning it) ended like that at both FLOWERS, so there the robot was probably not
where it thought it was: check with Paths only and "Pause at each point" (see "Before the first real run").

**Is the drivetrain the limit?** No. 535 rpm on a 104 mm mecanum wheel is 114.7 in/s free speed. Pedro's tuning
measured 75.5 in/s forward and 63.7 in/s strafe on this robot (66% and 56% of free, normal for a loaded mecanum
drive), and the simulator uses those numbers, so every time here is already for the 535 rpm drive. In the
simulator, a re-tune that measured 86 or 92 in/s forward saves only 0.3-0.4 s on HogRider and nothing on AF > SF,
because the legs are short and turning, lining up and aiming set the pace. Don't re-gear for auto, but do re-run the
Foresight tuning on a full battery, since the time checks come from its numbers.

Pose changes from the drawing (all in `FieldPoses`): the GARDEN is taken head on (the drawing took it from the side):
the robot lines up at `GARDEN_LINEUP` (11, 24) facing the audience wall, 3.5 in. off the grab line so legs arriving
fast don't run into the red wall, and drives in to `GARDEN_GRAB` (7.5, 10), its right side 0.6 in. off the red wall
and its front plates 0.5 in. off the audience wall. PARK is 1.4 in. further from the red wall (x 13.5) and 13 in. further
into the LOADING ZONE than drawn (y 105, see below), and the middle sweep is
y 112 to 32. The alliance FLOWER and GARDEN back-out spots are gone (the next leg backs out instead).

## The robot's shape, the dropdown and the FLOWERS

Measured from the CAD (`Biobuzz_Qual_Bot_1.step`) into `RobotShape`, in inches from the center of the four wheels
(the point Pedro's pose is for):

| | in. |
|---|---|
| Front (intake plates) / back / left / right bumper | 9.48 / 6.96 / 6.79 / 6.90 (16.4 long, 13.7 wide) |
| Farthest corner: what a turn in place sweeps | 11.61 |
| Dropdown down: wedge's front edge / bars either side of center | 12.23 ahead / 4.93 |
| Dropdown moving (144 deg, over the top): farthest ahead | 14.42, about 6 in. above the TILES |
| Dropdown down: wedge height | 0.43-0.79 above the TILES |

What the competition manual (9.7) gives for a FLOWER: the top opening is about 4 in. across, 21.5 in. up, with a
1.25 in. backstop; the **Retrieval Opening** at the bottom is about 3.55 in. tall and **3.57 in. deep**; the lower
ring sits on the TILES, 0.4 in. tall with a 2.79 in. hole the bottom POLLEN sits in; the middle and lower rings are
joined **on the wall side by square extrusion**. So the wedge can go about 3.57 in. into a FLOWER before it reaches
that extrusion. How far a FLOWER sticks out from the wall and how wide it is are only in the manual's Figure 9-12 and
the field CAD (ftc.game/field), neither of which could be read here: `RobotShape.FLOWER_DEPTH` / `FLOWER_HALF_WIDTH`
stay at the assumed 4.5 in. / 3.5 in. (see the checklist).

The dropdown can't go up or down at a FLOWER: on the way it swings 2.2 in. farther out than it reaches down, into the
FLOWER or the wall it hangs on. What the autos do about that:

- **The dropdown only moves with room.** It goes up or down only where its swing stays 5 in. off every wall
  (`AutoBlocks.DROPDOWN_WALL_CLEAR`), both where the robot is and where it will be when the 0.3 s move ends. At a
  FLOWER that is about 19.4 in. out from its wall: down at the line-up point, up once the robot has backed out.
  Before this, raising it at the alliance FLOWER grab swung it 0.6 in. past the wall line.
- **Slow at the end.** The pickup does the last 5 in. at 10 in/s (`FLOWER_END_IN`, `FLOWER_END_SPEED`; 5 in/s until
  2026-12-14), so it stops on the grab point (was 1.2-2 in. into the wall before this).
- **Line up, straight in, then press.** Every FLOWER the same way (2026-12-16): it lines up on the FLOWER's line with
  the dropdown going down, then drives straight in. Going in without the stop (`FLOWER_STRAIGHT_IN`, now off) hung on
  how it arrived, so one run could go in straight and the next line up first. The match log says which and why
  (`in straight: ...` / `line up first: 0.9 in. off its line, 0 deg off, sliding 12 in/s, dropdown down`). It goes in
  until the lowered dropdown's front edge is `ALLIANCE_FLOWER_WEDGE_GAP_IN` (2.5 in.) / `FLOWER_WEDGE_GAP_IN` (1.5 in.
  from the real far wall; both 0.5 in. deeper on 2026-12-16) from the wall by
  odometry: the drive in itself ends 0.75 in. short of that (`FLOWER_STOP_SHORT_IN`, where the drawn grab point is
  deeper) and the hold eases in the rest, pressing at most `FLOWER_PUSH_POWER` (0.25) if the FLOWER stops it short and
  nothing at the stop, for `FLOWER_HOLD_SEC` (1.0 s) (`driveAlong`: its own position
  control, `FLOWER_POS_K` / `FLOWER_POS_D`, since Pedro's hold coasted 1-1.5 in. past). 2026-12-15: at 1 / 2 in. with
  a 0.35 press it went too far in and the POLLEN jammed. Sim: deepest 2.95 in., settles at 3.0.
  Until 2026-12-14 it held a point 2 in. ahead instead, which Pedro turns into about 0.23 power: on the robot
  (IMG_4086) it stopped short, crept in, and left the POLLEN in the FLOWER.
- **Shoot facing the HIVE, then turn to the FLOWER, then lower the dropdown** (2026-12-14: at the far FLOWER the
  dropdown went down on the way in, then the robot spun ~160 deg to shoot and back, and the dropdown snapped). A
  leg into a FLOWER with a volley due at its line-up (`FACE_HIVE_BEFORE_FLOWER`) turns on the way so the robot arrives
  facing the up CELL (about 40 in. from it at the far FLOWER), stops and shoots with the dropdown up, turns to the
  FLOWER, and only then lowers the dropdown and goes in like the alliance FLOWER. The dropdown never goes down while
  the robot faces more than 15 deg off the FLOWER or turns faster than 30 deg/s (`EARLY_DROP_MAX_DEG`,
  `DROP_ALIGN_DEG`, `DROP_MAX_TURN_DEG_PER_SEC`); any turn in place over 15 deg raises it first
  (`TURN_DROPDOWN_DOWN_DEG`), and after a FLOWER it is all the way up before the next leg turns the robot. In the
  simulator the robot now turns at most 50 deg/s (a 3-4 deg line-up correction) while the dropdown is anywhere but up.
- **Leaving a FLOWER: back out, dropdown up, then turn** (2026-12-14: backing only to the zone's edge, 20.7 in. from
  the wall, left the dropdown 6 in. to swing; a hair short by odometry it stayed down, the robot turned, and it
  snapped). The robot now backs straight out to `RobotShape.LEAVE_FLOWER_IN` (25.4 in.) and waits until the dropdown
  is up before anything turns; if its swing ever has no room, it backs out more first. With a volley due after the
  FLOWER (`SHOOT_LEAVING_FLOWER`), it drives the next leg's own curve to the first point it can shoot from (at
  least `SHOT_OUT_MIN_IN` 36 in. out, `SHOT_MIN_DIST_IN`-`SHOT_MAX_DIST_IN` 32-60 in. from the CELL), heading held
  square until the dropdown is up and it is out of the zone, then turns to the HIVE while rolling in (the last
  `EXIT_SHOT_SLOW_IN` 14 in. at 12 in/s), stops facing it, shoots, and carries on along the leg. No pause-and-spin.
  It turns there only if it got within `EXIT_SHOT_REACHED_IN` (4 in.) of that point with the dropdown up and out of
  the zone; if the drive stalls short (pinned, blocked), it shoots from where it stopped without turning to the CELL
  (2026-12-15: a sim pin turned it 50-99 deg in the zone with the dropdown down). If that volley doesn't fire, the
  robot drives on to the end of the leg (the far FLOWER's line-up), stops facing the HIVE and tries there, then turns
  to the FLOWER, instead of trying again from the same spot and then skipping the far FLOWER (2026-12-15 on the robot).
- **Shimmy, then ease off before leaving.** After the hold, a tiny shimmy (`flowerShimmy`): back `FLOWER_SHIMMY_BACK_IN`
  (1 in.) and forward to where it was, twice, at most 0.8 s, the intake on, never deeper than the stop, so the POLLEN
  shakes loose into the intake (sim: ~0.85 in. each way). Then it backs off `FLOWER_EASE_OFF_IN` (1.5 in.) with the
  dropdown down and the intake on until `FLOWER_EASE_OFF_SEC` (0.4 s) is up, so the last one rolls in (pressing in held
  it in the FLOWER's bottom, video 2026-12-14), then backs out as before. All in, about 2.2 s at a FLOWER (was 2.6).
- **On the FLOWER's line** (2026-12-15: the far FLOWER was missed). The far FLOWER is on the B/C seam, the line the
  robot's left side starts on (FIRST's field CAD), so `SCORING_FLOWER_X` is `START_SEAM_X` + 0.4 (48.4); the drawing
  had 46.6, which put the robot 1.7 in. to its left of the FLOWER and its right dropdown bar (4.93 in. out) on the
  FLOWER's pipes (3.34 in. out). It only goes straight in from a leg within 1 in. of the line (`STRAIGHT_IN_OFF_IN`,
  was 2), else it lines up first, and while it holds, shimmies and eases off it is also pulled sideways onto the line
  (`FLOWER_SIDE_K` 0.12 power per inch, at most `FLOWER_SIDE_MAX` 0.18). The far FLOWER's stop is
  `FLOWER_WEDGE_GAP_IN` 1.5 from the real far wall (see "Where to put the robot"), as deep as the alliance FLOWER
  really goes (2.5). The modular autos go 1.0 in. deeper there (`MODULAR_FAR_FLOWER_DEEPER_IN`, 2026-12-17). If it still looks off to one side, `SCORING_FLOWER_X` is the number to move (+ = toward the HIVE).
- **Back out square, then turn.** After a FLOWER pickup the robot backs straight out of the FLOWER's zone (19.9 in.
  from its wall) before it turns or starts a volley leg (`AutoBlocks.leaveFlower`). Within 13.7 in. of a FLOWER
  (center to FLOWER: the down dropdown's sweep plus 0.5) every heading rule keeps the robot square to its wall
  (`RobotShape.flowerHold`). Before this, a stop-and-shoot at the far FLOWER turned up to 180 deg right at it.
- **Pass wide.** Legs that only pass a FLOWER keep 17.7 in. off it (`Router.FLOWER_CLEAR`): outside that hold, plus
  2.5 in. for the robot cutting inside a curve.
- **The camera leaves balls beside a FLOWER alone** (within 10 in., say one knocked off it,
  `AutoBlocks.CAMERA_FLOWER_MARGIN_IN`): driving up to one, the robot's side would hit the FLOWER.
- **The GARDEN pickup brakes for its last 5 in.** (`FLOOR_END_IN`, `FLOOR_END_SPEED`): wall touches there went from
  24-26 in/s to 11-12 in the simulator.

In the simulator, across every auto (112 runs): the dropdown never moves within 6.4 in. of a wall, the robot is never
more than 1 deg off square next to a FLOWER, passes FLOWERS by 2.8 in. or more and touches a wall at 12 in/s at most.
`tools/autosim/check_verify.py` (CI) fails any run that breaks these. In the 336 stress runs (shoves, start delays,
short pickups, drift, current faults) every auto still finishes and parks; only a 10-13 in., 20-35 deg shove right
beside a FLOWER puts the robot against it (8 of 84 shove runs). The cost is 0.1-1.4 s per auto (AF > SF 9.5 to
10.6 s), with 8 s or more still spare in every one.

## The game rules the autos follow

From the BIOBUZZ Competition Manual (Team Update 12). What each auto does about each rule, and what the simulator
checks (`tools/autosim/check_verify.py` fails a run that breaks a checked one):

| Rule | What the autos do | Simulator |
|---|---|---|
| G304 setup: fully on our side (columns A-C), touching the wall, out of the LOADING ZONE and every FLOWER, 4 POLLEN, inside an 18 in. cube (R102) | START (54.79, 6.96): back bumper on the audience wall, left bumper on the B/C seam, all of the robot in column C. Robot 16.4 x 13.7 in. in the CAD, 11.9 in. tall with the dropdown down (check it stowed) | |
| G401 no driver input in AUTO; G305 AUTO timer on | Gamepad 1 is only read in INIT (the menu); nothing moves in INIT | |
| R105 / G416: within 18 x 24 x 29 in. at all times | Dropdown down 19.2 in. long, at the top of its swing 21.4 in.; 13.7 in. wide | |
| G402: the other side is theirs in AUTO (contact with their robot or controlling their elements there: MAJOR FOUL) | No part of the robot crosses the middle (x 72): heading rules keep the outline 5 in. off it (3 in. turning in place), and big turns near it go the long way round (`Heading.middleSafe`, `middleTurnVia`). Moving legs check this from the path point and from where the robot really is (`Heading.robotX`), whichever is nearer the middle: off the end of the middle lane at full speed the robot ran 4.8 in. wide of its path, and its turn toward the near CELL put a corner 0.4 in. over (sim, PATHS ONLY, 2026-12-15). Camera search areas stop at x 64 | Closest 0.2 in. in the CI runs (0.1 in. pinned after a FLOWER); only a 10-13 in. shove toward the middle takes it over |
| G406 / G418: no damage, no shaking a FLOWER, no hitting the wall to knock elements out; POLLEN only out of the bottom | FLOWER pickups creep in and do the last 5 in. at 5 in/s, the wedge goes in the Retrieval Opening, the dropdown never moves near a wall | Wall touches 12 in/s at most |
| G407: control 4 at most | By the plan: after a full pickup the intake stops until the next volley (`fullByPlan`). FLOWERS and the GARDEN start with 4 each | |
| G409: don't catch what a TIPPED HIVE drops until it hits something else | The middle sweep starts `G409_CLEAR_SEC` (1 s) or more after the last volley, and on any leg the intake stops while the robot is under our HIVE within 1 s of a volley (`AutoBlocks.g409`); sim: 1.4 s at the soonest | Fails under 1 s |
| G410 / G408: NECTAR only into FLOWERS in the last 60 s; never the other alliance's | The autos never put anything in a FLOWER. A TIP drops our CELL's NECTAR under the HIVE: the middle sweep may pick ours up (it counts toward the 4); it must not take theirs | |
| G415: no grabbing or hooking field elements (a concave shape partly round a FLOWER is fine) | The wedge only slides into the Retrieval Opening | |
| G417: tip the HIVE only by launching into the up CELL | Volleys only into the up CELL, never from under the HIVE frame, paths 11.8 in. off it | Feeding off-side = 0 |
| G403: still between AUTO and TELEOP | Every auto ends 8 s or more before 30 s; the SDK stops the OpMode at 30 s | |
| LEAVE (3) and AUTO PARK (5), judged at the end of AUTO; SWARM RP at 16 LEAVE + PARK points | PARK leaves the robot about 3.8 in. off the red wall (LEAVE) with a corner 7.2 in. into the LOADING ZONE at least (sim; the tape counts as in) | Fails under 1 in. |

## The HIVE rule every auto follows

Our HIVE is a seesaw: one CELL up, one down. We always start on the side whose CELL is up (the **near** CELL:
AUDIENCE for red, SCORING for blue), and it already holds 3 NECTAR, so the preload tips it and the **far** CELL comes
up. A CELL can only be reached from the half of the field it faces, never from under the HIVE frame, and shooting
the lowered CELL scores nothing and can stop the TIP (manual 10.5.1). So `HiveSide` + `AutoBlocks.shootDuring`:

- fire each volley only once the robot is on the up CELL's half and will stay there for the whole volley;
- if a leg starts on that half but leaves it too soon, drive slower until it crosses (stop and shoot first only if
  that isn't enough);
- count what goes into the up CELL and flip `HiveTracker` to the other CELL when a volley should have tipped it
  (`TIP_AT` = 8 POLLEN, the 3 staged NECTAR counting as 4: the preload tips it, then 2 full loads per tip). With `CAMERA_SETS_RAISED` on (off by default) the camera wins if it sees something else;
- keep the POLLEN rather than shoot the lowered CELL if the robot never reaches the right half.

The turret only swings `TurretConstants.MIN/MAX_ANGLE_DEG` (+/-132, the 2026-12-02 gear train) from the robot's front, so the robot also has
to face the HIVE well enough for the turret to reach the up CELL (`HiveSide.turretReaches`, 5 deg inside the
limits). Travel legs handle that with `Heading.aim` (above). A standing shot turns the robot first
(`AutoBlocks.faceHive`), and every pickup lines up with its first leg before it starts (`lineUp`, holding the robot
on the pickup's line), so a FLOWER is never entered mid-turn. With the aim heading the turret's range barely matters
any more. Every turret number the auto uses comes from Ethan's `TurretConstants` (travel, rate, on-target tolerance,
`STILL_HOLD_DEG`), and the volleys aim with the team's `TurretCommands.track`; the auto has no turret limits of its own.
Shooting uses the one shot table (`FlywheelConstants.TABLE_*`), like TeleOp (the ball-count offset was removed
2026-12-14).

**The HIVE didn't tip** (tip check off, `AutoBlocks.RETRY_MISSED_TIP`). A volley that should have tipped the HIVE but
missed leaves the camera seeing the old CELL still up. The robot then holds a load it can't shoot from the far
FLOWER, and it used to skip every pickup after that (G407) and drive on (video 2026-12-14: dropdown down at the far
FLOWER, then off to the GARDEN). Now, holding POLLEN with the up CELL out of reach from where it is and from the next
pickup, it drives to the tuned spot in front of the HIVE, shoots it again (which should tip it), and carries on with
the plan from the tuned spot, the time checks still deciding the last pickup and PARK. Once per auto, only with
`RETRY_TIP_MIN_SEC` (12 s) left. The dropdown no longer goes down on the way to a FLOWER the robot would have to skip
like that.

`TIP_AT` was measured on the team's HIVE (2026-12-08): 8 POLLEN tip an empty CELL, 3 NECTAR + 4 POLLEN the starting
one, 3 + 3 doesn't. Telemetry shows `HIVE: far CELL (SCORING) up, 4 in it, 1 tip`.

### Checking each TIP (init menu: HIVE tip check)

Shooting isn't reliable yet, so a volley that *should* tip the HIVE (the count reaches 8) may not. The count alone
would then send the next load to the other CELL, which is still down. With the tip check on:

1. The turret turns to the new CELL at once, as before, and `HiveTracker.expectTip` starts a check. Frames that still
   show the old CELL up don't count for `TurretConstants.TIP_SETTLE_SEC` (1.5 s: POLLEN still in the air, the HIVE
   swinging). After that, 3 frames of the old CELL up = it didn't tip; 3 frames of the new CELL up = it did.
   (Before this, a camera frame of the old CELL put it back within 3 frames, long before the HIVE could swing.)
2. It didn't tip: the old CELL is up again, counted as one short of tipping, and the turret goes back to it.
   Telemetry: `1 expected tip didn't happen (shooting it again)`.
3. Before each leg it decides with what the camera has said. It only waits for an answer that's due in a moment
   (up to `TIP_SETTLE_SEC` + `TIP_ANSWER_SEC`, 1.9 s, after the volley: after a quick pickup like the GARDEN). It
   never waits longer: from a FLOWER or the GARDEN the HIVE is behind the robot, out of the turret's reach, so the
   camera mostly can't see it there. An answer that comes later still counts at once for where the volleys go, and
   at the next leg for where the robot goes. Then:
   - holding POLLEN, and on that CELL's half or going there next: no change, the next volley goes into it (standing,
     if it's just out of a FLOWER);
   - otherwise **refill**: drive to the nearest pickup not used yet on that CELL's half (our half: alliance FLOWER or
     GARDEN; far half: far FLOWER; else the middle), shooting what it holds into the CELL on the way, take it, and
     check again. Telemetry: `tip check: the HIVE didn't tip, refill at the GARDEN`;
   - full, on the wrong half, nothing left to take on the right one: drive back to where a pickup there starts just
     to shoot (`back to shoot it from the alliance FLOWER`).
4. It keeps doing that while AUTO has time for the trip, the pickup, the volley and PARK (`AutoBlocks.TAKE_*_SEC`,
   the drive estimate x `DRIVE_ESTIMATE_SCALE`, `REFILL_MARGIN_SEC`, the routine's PARK check). Once the HIVE tips,
   it carries on with the plan's pickups it hasn't taken (in order, as time allows), then PARK. The plan's last
   pickup needs `FAILED_TIP_EXTRA_SEC` (3 s) more than usual after a TIP that didn't happen.
5. Parked with time to spare and the CELL still not tipped (say the last volley missed): it leaves PARK to refill or
   shoot it, but only with `PARK_LEAVE_MARGIN_SEC` (2 s) more in hand, and then always drives back to PARK.
6. The camera never sees the HIVE (blocked, or the turret turned away): the count's TIP stands, exactly as before.

All of this needs `AutoBlocks.CAMERA_SETS_RAISED` on (off by default: the count decides, and none of it happens).
Shooting OFF (test mode) and Paths only ignore what the camera sees about TIPs anyway: nothing is shot, so the real HIVE
never tips, and the robot drives the legs a match would.

It's OFF by default: turn it on in the init menu once the camera reliably sees the HIVE after a volley.

In the simulator (`tools/autosim/tipcheck.sh`, which turns it on) every auto, red and blue, both shooting modes,
passes every check with the first TIP missing, the second, the first two, all of them, the answer 5 s late, and a
blind camera. When every TIP happens it drives exactly as before. Two things keep its detours safe: one that starts a
few inches from the middle (a late answer at the top of the middle) first slides straight back onto our side before
turning (G402), and the refill from the middle into the GARDEN (`MIDDLE_TO_GARDEN`, which comes in sideways) runs its
last 16 in. at 12 in/s so it doesn't slide on into the red wall (`AutoPaths.SIDE_ARRIVAL`). A turn in place that can't
clear the middle either way round also slides back first. The HogRider with the preload's TIP missed shoots the
alliance FLOWER's 4 into the near CELL before leaving it. `ALLIANCE_FLOWER_TO_GARDEN` is never used for these
detours (no auto drives it, and in the simulator it hits the audience wall at ~31 in/s). On the field: check that the
camera sees the HIVE after a volley (telemetry says `checking the tip` until it does) and time `TIP_SETTLE_SEC` (film
a TIP: last POLLEN leaving the shooter to the HIVE at rest, plus 0.3 s).

## The auto menu

**HogRider** (`HOG_RIDER`) is our drawn auto (the default until 2026-12-18):

1. Drive straight ahead to the tuned spot and shoot the preload into the near CELL (this tips the HIVE)
2. Pick up from the alliance FLOWER (the dropdown goes down while it lines up)
3. Back out and drive to the far FLOWER, shooting those into the far CELL once across the middle
4. Pick up from the far FLOWER
5. Back out and drive to PARK, shooting those into the far CELL on the way (this tips the HIVE), and park

Until 2026-12-17 it then went on to the GARDEN and shot that load into the near CELL from the tuned spot; the team
dropped that ("shoot and park"). For it back: `HOG_RIDER(..., AF, SF, GDN)` with the time checks in the comment
above it in `Routine.java`, and `HOG` in `tools/autosim/pick.py`.

**The non-modular HogRider** (init menu "Auto type: NON-MODULAR", `HOG_RIDER_FIXED`, `HogRiderFixed.java`) is one
fixed list instead of a plan from `AutoBlocks.plan()`, so every run does the same thing in the same order. It uses
odometry only: nothing the camera sees changes anything, not even which CELL is up (the list says which, through
`HiveSide.script`). Instead of a camera TIP check, the near CELL gets a backup volley from the same tuned spot:

1. From the usual START, straight ahead to `TUNED_SHOT` (36 in. from the near CELL, the table's row), stop (onto the
   spot if more than 1 in. off), preload into the near CELL
2. To the GARDEN and take it head on (front first, facing the audience wall)
3. Back straight out of the corner, across to `TUNED_SHOT` again, stop, 4 more into the near CELL (the backup: the
   HIVE tips even if the preload missed)
4. Alliance FLOWER (the same pickup code as HogRider)
5. Back out, dropdown up, drive to `FAR_SHOT_1`, stop, 4 into the far CELL
6. Far FLOWER
7. Back out, dropdown up, turn to the far CELL (`FAR_SHOT_2_DEG`), 4 into it (this tips the HIVE), PARK

No middle sweep, no time checks, retries, skipped pickups or held volleys. A volley feeds once the turret is on target
and the flywheel ready, or after `READY_MAX_MS` (600) for the flywheel and `AIM_MAX_MS` (1500) in all. The one clock
rule: with `PARK_BY_SEC` (3.0) left it stops whatever it is doing and parks. In the simulator it finishes at 27.3 s
with 4 volleys; if the flywheel never reads ready, or with a 2 s start delay, the last volley is cut off and it parks
with those 4 loaded (so the far CELL doesn't tip).

Every other auto is the same four pickups in a different order or with some left out:

| Code | Pickup | What happens |
|---|---|---|
| AF | alliance FLOWER (red wall) | line up, dropdown down, creep in; back straight out, dropdown up, then turn |
| SF | far FLOWER (scoring side, far wall) | line up, dropdown down, creep in; back straight out, dropdown up, then turn |
| MID | the middle (x = 58.75) | sweep y 112 to 32 with the intake on, grabbing loose balls, and keep going |
| GDN | GARDEN (audience-side corner) | head on: line up beside the red wall facing the audience wall, drive straight in with all 4 across the intake; the next leg backs out |

`Routine.java` holds one line per auto, e.g.
`HOG_RIDER(..., AF, SF)` (see the file for its time checks).
`AutoBlocks.plan()` turns that into the full routine with one rule: shoot the preload on the way to the first
pickup, each load on the way to the next pickup, and the last load on the way to PARK, each into the up CELL as
above. The two `need(...)` values are time checks: skip the last pickup (then park from the one before), or shoot
instead of parking, when AUTO is too short (if it can't shoot from where it is, it heads for PARK anyway; after
shooting instead, it still parks if the drive there fits in the time left). They're
measured from the start of the piece, the volley before it included; a third value is for stop-to-shoot when the
robot is known empty there (no standing volley first). `rest(...)` is the time the plan still needs after each
pickup, for each shooting mode (see the camera section).

The other 10 autos are the fastest good order for each set of pickups, out of every order run in the simulator
(`tools/autosim`): orders that would shoot a lowered CELL, that only work if the middle finds no balls, that drive
into a wall, or that have no clean path between two pickups were dropped. They're sorted by HIVE tips. The menu page
(`tools/autosim/menu`, also the BIOBUZZ Auto Menu artifact) replays each one on the field from the simulator,
lists every order tried and why it's out, filters by what your partner uses, and copies an alliance sheet.

```
FieldPoses   every spot, written once for RED; Alliance.fromRed() rotates it for BLUE
Leg          the four pickups + a generated travel leg between every pair of pickup ends
Pickup       AF / SF / MID / GDN: where each pickup starts, what it does, where it ends, which way it's left
Router       plans a travel path between any two spots (the generated legs, and re-plans on the robot)
AutoPaths    builds every leg as a Pedro path in init; re-plans a leg from where the robot is if it's off it
Aim          what the heading does on the current travel leg (aim for the volley, then line up)
AutoBlocks   drive / floorIntake / flowerIntake / shootHere / shootDuring / park / ifTimeLeft / plan
HiveSide     which CELL is up, where it can be shot from, and when our shots tip it
Routine      one line per auto
AutoCommands follow-with-stall-guard and step labels for telemetry
```

## Make a new auto

A new pickup order is one line in `Routine.java`:

```java
SF_AF("2 tips: SF > AF", "far FLOWER, alliance FLOWER",
        need(9, 13), need(3.5, 5.5), null, SF, AF),   // null rest: no camera grabs or retries
```

Check it in the simulator first (`tools/autosim`, `java -cp out FastSim RED ORDER:SF,AF true 34 x` from `.build`): an
order whose loads can't reach the up CELL shows `holds=1`. If init telemetry says a leg is missing, rerun
`tools/autosim/run.sh`. Anything that isn't a pickup order can still be written block by block, like `PATH_TEST`.

## Add or change paths

Moving a pickup spot: change it in `FieldPoses`, then run `tools/autosim/run.sh`. It re-plans every travel leg,
re-runs every order, picks the best ones again and rewrites `Leg.java`, `Routine.java` and the menu page's data.

Drawing a leg by hand instead:

1. Draw on the **red** side in the Pedro visualizer, export the `.pp.json`.
2. `python3 tools/pp_to_legs.py MyFile.pp.json --names NAME_1,NAME_2,...`
3. Paste the printed lines over the generated leg of the same name in `Leg.java` (run.sh would overwrite it).

## Before the first real run

- [ ] Pedro is tuned (`pedro/Constants.foresightConfig`), and the simulator uses those numbers. Time the real autos;
      if they're more than a second off, change the robot model in `tools/autosim/sim/FastSim.java` (`SimLoc`) and
      rerun `run.sh`, which re-times every check.
- [ ] Run **Path test** with nothing loaded, red then blue, before any full routine.
- [ ] Tape-measure the robot against `RobotShape` (bumpers from the center of the wheels, the dropdown's reach down
      and at the top of its swing): the CAD isn't exactly the robot, and START and every wall and FLOWER rule come
      from these. Correct them and rerun `run.sh`.
- [ ] Measure a FLOWER's footprint (how far it sticks out from the wall, how wide it is) and set
      `RobotShape.FLOWER_DEPTH` / `FLOWER_HALF_WIDTH` (assumed 4.5 and 3.5 in.). The manual's text doesn't give it:
      it's in Figure 9-12 and the field CAD (ftc.game/field). Rerun `run.sh`.
- [ ] Where the dropdown should stop in a FLOWER: at the drawn alliance FLOWER grab (x 13.0) the wedge ended 0.1-0.4
      in. from the wall (front plates 3 in.), at the far FLOWER grab 4 in. (plates 7 in.). Both FLOWERS are the same,
      so one grab is off by about 3.7 in. The robot went a little too far in at the alliance FLOWER, so (2026-12-15)
      its grab moved 1 in. out (x 14.0) and its press stops with the wedge 2 in. from the wall
      (`ALLIANCE_FLOWER_WEDGE_GAP_IN`): the sim's deepest point there went from 0.1 to 1.0 in. off the wall. The legs
      out of it still start at the drawn point (`ALLIANCE_FLOWER_LEAVE`, x 13.0, also `Pickup.AF`'s exit): started
      from x 14.0, the tip check's detour back to that FLOWER picked up the leg to the tuned shot instead of
      re-planning, and turned 110-120 deg beside the FLOWER (sim). The manual puts square extrusion on the wall side of
      the 3.57 in. deep Retrieval Opening, so with a 4.5 in. FLOWER the alliance grab pushes the wedge about 0.5-0.8
      in. into that extrusion (G406 / G418 if it shoves the FLOWER), and the far grab only reaches 0.5 in. into the
      opening. Push the robot in slowly by hand, note where the wedge does its job, set both `*_FLOWER_GRAB` from
      that and rerun `run.sh`. Meanwhile the press at the far FLOWER (`FLOWER_WEDGE_GAP_IN`) takes it ~3.5 in. past
      its grab, to the wedge 1 in. from the wall; at the alliance FLOWER it stops at 2 in.
      Watch that 0.35 power doesn't shove a FLOWER (G406 / G418); lower `FLOWER_PUSH_POWER` if it does.
- [ ] Wedge height: down, the wedge's lowest edge is 0.43 in. above the TILES in the CAD, 0.03 in. over the FLOWER's
      0.4 in. lower ring. If the real dropdown sits any lower it will catch the ring: check it rides over.
- [ ] POLLEN camera position: the CAD has the PollenCam 7.54 in. ahead of center and 5.49 in. up, but
      `PollenConstants` says `CAMERA_FORWARD` 3.50 and `CAMERA_HEIGHT` 4.21. If the CAD is right, every ball the camera
      places is about 4 in. off. Measure it and fix `PollenConstants` before turning the camera on.
- [ ] POLLEN camera: check `Pickup` camera areas and `PollenConstants.PICKUP_TIMEOUT_MS` on the field before turning
      it on in a match.
- [ ] Time a volley of 4 to see how short `IntakeConstants.FEED_ALL_SEC` (1.0) could be.
- [ ] POLLEN camera count: watch "POLLEN on board" while feeding balls in by hand at different speeds. Tune
      `PollenMap.INTAKE_MOUTH_IN` (where the rollers grab a ball) and `AutoBlocks.FULL_STOP_MS` (how long the intake
      runs after the 4th goes in).
- [ ] GARDEN head on: `GARDEN_GRAB` stops the front plates 0.5 in. short of the audience wall and runs the right side
      0.6 in. off the red wall; in the simulator the robot touches at up to 12 in/s. Check all 4 POLLEN go across the
      intake. If it bangs, move `GARDEN_GRAB` out another inch.
- [ ] `PARK` (13.5, 105) gets a corner at least 7.2 in. into the LOADING ZONE in the sim (y 96-120 from the drawing;
      the CAD's is 94.5-117 from the audience wall). Until 2026-12-15 it was the drawing's (13.5, 91.7), only 2.1 in.
      in, and the robot, short on time, stopped a couple of centimeters out of it.
- [ ] The `need(...)` / `rest(...)` values in `Routine.java` come from the simulator: rerun `run.sh` once the
      model matches the real robot.
- [ ] Turret pre-aim: watch the turret through a big turn; if it fights the turn, `PRE_AIM_TURRET = false`.
- [ ] Shoving: the re-plan is tested in the simulator only. Push the robot by hand during a Path test leg and watch it
      re-plan (telemetry shows "(re-planned)").
- [ ] Flywheel always on: check the battery holds up for a full match with it.
- [ ] Which legs are FLOWER pickups (dropdown) vs floor pickups is a reading of the drawing: check `Routine`.
- [ ] Turret: find the real travel limits with ServoCalibration and set MIN/MAX_ANGLE_DEG; the autos only shoot
      when the up CELL is inside them.
- [x] HIVE: 8 POLLEN tip an empty CELL, 3 NECTAR + 4 POLLEN the starting one (`HiveSide.TIP_AT`)
- [ ] HIVE tip check: after each TIP volley the camera has to see the HIVE (telemetry `checking the tip` clears).
      Time a TIP and set `TurretConstants.TIP_SETTLE_SEC` (last POLLEN out to the HIVE at rest, plus 0.3 s).
- [ ] HIVE: check the near/far split (`MIDLINE_Y`) matches
      where the turret can really score each CELL from, and agree with your partner who shoots into the HIVE when.

## Ivy gotcha

Ivy 1.1.1's `sequential`, `parallel` and `race` lose a loop at every hand-off: use the ones in `AutoCommands`
(same API). `Groups.loop(...).until(...)` interrupts its child, so a step after it never runs if the loop is cut
short: put clean-up after the loop, not inside it.

`Command.NOOP` never finishes in Ivy 1.1.1 (its `done()` is always false). Don't use it as a "do nothing"
step in a routine: use `Commands.instant(() -> {})`. `PollenCommands.collectNearest` was returning it when no
POLLEN was visible, which would have frozen any auto that used it; that's fixed.

## Merging into master

Almost everything here is new files. Only four files the rest of the team also edits are changed:

| File | Change |
|---|---|
| `opmodes/BioBuzzAuto.java` | rewritten: the init menu and the routine runner |
| `subsystems/intake/Intake.java` | one method added: `unjamming()` (`readCurrentA()` went with the current count, 2026-12-16) |
| `subsystems/pollen/PollenTracker.java` | `sightings()` added (every POLLEN in view, not just the nearest) |
| `subsystems/pollen/PollenCommands.java` | one line: no `Command.NOOP` (it hangs in Ivy 1.1.1, see above) |

`IntakeConstants` is untouched. Auto's feed time is
`IntakeConstants.FEED_ALL_SEC` (since 2026-12-12), so changing it changes auto's timing: rerun `tools/autosim/run.sh`.

**Until it's merged:** try not to edit those four files on master. If someone does, press "Update branch" on the pull
request (it merges master in) and let Robot checks run. If git reports a conflict:
- `BioBuzzAuto.java`: keep this branch's version and redo the master change on top of it.
- `Leg.java`, `Routine.java`, `tools/autosim/menu/data.json`: keep either side, then rerun `tools/autosim/run.sh` and
  commit what it writes.

**Robot checks** (`.github/workflows/robot-checks.yml`) run on every pull request and every push to master: the
robot app must build, and every auto (both alliances, both shooting modes, camera on and off) must finish and park in
the simulator with every volley counted right. On a pull request GitHub tests the branch already merged into the
newest master, so a clash with code that landed since (a renamed method, a removed field) fails there, not on the
robot. To make it stick, add a rule for master in the repo's Settings > Branches that requires "Build TeamCode" and
"Every auto in the simulator" to pass before merging.
