# Findings: scenarios

The robot's scenarios as a player commands them (`tools/sim/scenarios.py`): each
scene placed, the worker's session driven, the world's truth the referee. What
bears the robot off the soles: [support](support.md). The board's findings:
[FINDINGS](../FINDINGS.md).

## The bench before the robot's laws for them

Stairs of 0.15 x 0.30 m, ramps of 10 deg; walked at 0.69 m/s from 1 s, then stopped;
the stunts as their entries said. 6 of 19 met.

| scenario | stood | fell at s | went m | rose m |
| --- | --- | --- | --- | --- |
| wall, tree | yes | - | -0.02, 0.20 | 0 |
| sill 35 mm | yes | - | 3.29 | 0 |
| rug | no | 6.03 | 2.82 | -0.64 |
| hole 10 cm | no | 3.67 | 1.63 | -0.73 |
| slick patch, snow, asphalt | yes | - | 2.01, 2.80, 2.50 | 0 |
| ice | no | 11.24 | 1.42 | -0.74 |
| stairs up | no | 3.00 | 0.57 | -0.45 |
| stairs down | no | 6.87 | 2.75 | -0.77 |
| ramp up | no | 11.10 | 1.64 | -0.24 |
| ramp down | yes | - | 3.38 | -0.10 |
| across a ramp | no | 4.90 | 0.81 | -0.83 |
| chair, bed | yes | - | 0.04 | 0 |
| mattress | yes | - | 0.04 | 0 |
| hop down, up | down: yes; up: no, 2.19 | | 0.01, -0.78 | 0, -0.78 |

- `sit_chair`, `lie_bed` and `lie_floor` crouch the robot 8 cm and hold the
  crouch: the pelvis 0.898 -> 0.817 m, a seat at 0.45 m never touched; on the
  mattress the robot stands. The tilt was all the stunts' checks read.
- `hop_down_chair` from the seat leaves the robot standing on the seat;
  `hop_up_chair` falls at 2.19 s with the chair no longer moved under the robot
  mid-hop.

## A touch, and the shove as one

- A shove is a hand on the robot: the edge feels what the world applies to the
  robot's bodies as touch. A touch above the soles not within 50 deg of the
  robot's going stops the robot - a brake, a step, a stand -, one along the
  going the robot walks out; the robot goes on as told 1.5 s after the touch is
  gone, and going toward what was felt is cut for 3 s.
- That cut had lost its sign as the filter was written without branches
  (`touch._against`, `wbc_touch.c`). Walked into a wall, the robot felt it dead
  ahead, went on ahead, and was refused its way back; left was always free,
  right always cut. The python and the C were held to each other alone, and
  agreed. The push's own sign counts now, held at eight headings and on the
  loop (`felt_kit.py`).
- W let go at a bump and held again within the 3 s moved nothing for as long as
  it was held: the page tells a twist as it changes, the touch refused it then,
  and nobody told it again. A key the robot took nothing of waits now, as one
  its cocoon refused does (`worker_heard.key_told`; view_states.md).
- A stop told a slow walk is taken at its next landing: 0.16 to 0.30 m on from
  0.15 to 0.6 m/s, however slow. The cocoon reckoned it from the speed of the
  instant, which swings by half within a step, with the text's horizon, 0.18 s,
  for its lag: 0.04 to 0.15 m at the slowest. Before a stool the robot ended 9
  to 14 cm from the rim, from 16 starts 5 mm apart. With a step's time for the
  lag, 0.44 s, it ends 15 to 29 cm off (`stops_kit.py`), and still creeps up to
  a bed.
- 80 N for 0.12 s, eight ways, four moments a quarter stride apart: standing
  30 -> 32 of 32 held, walking at 0.69 m/s 19 -> 24 of 32 (aside 1 -> 5 of 8).
  Braked on every touch, a shove from behind fell the robot as the brake's stand
  came on a timer with the capture point 0.34 m ahead.
- On the open floor, the page's room taken away (the room's far wall and door
  felled the robot at 3.2 m on snow): 14 of 26 met, ice among them, and all
  seven of a player's sequences. Laid turned 2e-4 rad either way, 12 hold every
  time (`test_scenarios`); the wall's stop and a spin in place do not.

## A stop

The whole bench, each scenario laid 0 and 2e-4 rad either way, the 80 N polar,
the kept replays at theirs: 40 of 78, standing 31 and walking 24 of 32, replays
5 of 9.

- A swing begun is finished (`stride.beat`): 41 of 78, the spin in place, which
  fell at 7.94 s, standing; nothing else moved, the robot's walk the same to the
  digit.
- Trips on a flat floor: turning, the toes scuffed the floor at 0.6-6.6 mm where
  the toes' corners read 17-35 mm; the stumble those scuffs fired carried the
  turns' play, a hop after a stop and the sill through the stops, by chance.
- The brake said 0.85 Hz and lift 0.7 where the robot's walk is 0.94 and 1.05:
  left unchanged, the stops after a walk and a turn stood at every wobble
  (replays 9 of 9), walking shoves 27.
- Over a swing the robot's walk holds the capture point's lead on the centre of
  mass, 0.19-0.20 m start to end at 0.69 m/s, where a linear inverted pendulum
  on the sole foresees 0.35-0.36: the rhythm hurried by the pendulum acted on
  the robot's plain walk in 4 to 7 % of the passes and moved the walk, 2.57 ->
  3.58 off a woman's.

The laws now: the robot's capture point past the soles - flat, past the ZMP's
margin - steps the robot (`stride.beat`'s need), the stumble and the parry gone;
a row that halts the rhythm waits while the robot steps (`waits.held_rows`); an
edge met raises the swings by the edge's height, read at the toes' tip
(`touch`); the heading goes with the pelvis only in a turn asked. 45 of 78 -
fifteen scenarios at every wobble, the hole among them for the first time -,
standing 32 and walking 23 of 32, replays 9 of 9; the robot's walk 51.0 s, 0.69
m/s, 412 J/m, 2.61 off a woman's.

- Walking shoves by way: forward-aside 1 of 8 where 5, aside and back-aside 8 of
  8 where 5. The robot's heading after the going too, walking 18 and the hole,
  the wall and the tree lost (the rug met); after the pelvis, the sill fell: a
  yaw of 0.22 rad off the floor turned the way and the robot crabbed into
  APART_M.
- Stepping through a hop's load the robot left the floor rolling and landed at
  60 deg: the need fires on a drift of 0.19 m/s after a stop; held back, the hop
  waits.

## One command

The page's keys send a twist and verbs, as an agent does
(`humanoid_keys.twist`): in the robot's own frame, W S on at 0.69 m/s (1.4 on
Shift, straight) and back at 0.35, A D a turn at 0.7 rad/s, in place or on an
arc with W S; Q E a sidestep at 0.5, alone. Every twist the keys send lies
within the bench's plays (`test_views_humanoid`).

- The robot's turnabout - in place 2 s, an arc 1 s, a walk 2 s, a stop
  (`play_about`) - held 5 of 13 wobbles. In place then a walk, in place then an
  arc, an arc then a walk, an arc of 3 s, each with a stop: 13 of 13.

## A swing's own clock

Each swing's share runs ahead of the rhythm's (`stride.hurried`, `modal.LEAD`)
as far as lands the swing before the robot's capture point is a leg's reach
(0.35 m) across past the soles that stood, on the swing's own side; the rhythm's
angle untouched. The robot's plain walk the same bit for bit (the pose hashed
each second for 20 s).

- The bench: 50 of 81 scenes, walking 80 N shoves 23 -> 26 of 32 (forward-aside
  1 -> 3 of 8), standing 32, replays 9 of 9; `play_about` 5 -> 8 of 13
  wobbles, the turns and the weave 13 of 13.
- Measured along the robot's way too, the capture point runs past the standing
  sole every step of a walk: the plain walk hurried from 10 s on. With no sole
  standing the capture point read 1000 m past the soles and a swing slammed down
  at 3 times the pace: a kept replay fell at 12.78 s.
- On either side or the swing's own, `play_about` the same: the left sole lands
  at 6.75 s (6.9 unhurried), the capture point still 5 cm past the sole.

## The terrain's scenes

- The base plane, the hole's bottom 10 cm down, lay over every descent: the
  stairs down and the slope down were a 10 cm dip, the slope down's goal (0.45 m
  lower) out of reach; the stairs' landing (1.5 m) and the slope's top (1.2 m)
  ended in a drop before a 7-10 s walk did. The bench's floors now go on 6 m
  (`UPPER_M`), a descent's on the base plane laid at the foot; the page's room
  keeps a house's landing.
- On the floors, at every wobble: stairs up down at 2.95-2.98 s, down at
  3.24-3.45, the slope up at 6.36-7.19, down at 3.99, across at 3.30-3.43, the
  rug at 5.91-5.96.
- The stairs up: both feet stay at the first riser - the right's swing bumps the
  riser and lands at the riser's foot, the left lands on the nosing and slides
  off - while the robot's body runs on 0.28 m ahead of both and pitches onto the
  stairs at 2.95 s. The step leg joining the stance steps the robot's height
  reading 0.20 -> 0.61 units, asked 10 m/s^2 up in a pass; a sole lifting off
  while still stood reads the legs shortening 5 units a second. Each read
  otherwise - legs by load, to the robot's floor, the rate from the centre of
  mass - the robot still fell at 2.87-3.0 s and the slope earlier; each sole
  landed past the edge met, the sill fell at 6.8 s.
- A swing past the rhythm's end and not down checking the robot's going as far
  as the swing is late: up the ramp 0 -> 5 of 13 wobbles, but the robot's stop
  at the tree, stepping in place, moved at one (12 of 13). Only past 70 ms of
  lateness - the swings of the robot's plain walk and turns 7 ms late at most,
  stepping in place at the tree 68, over the ramp's crest 106 at the median -:
  the tree 13, the ramp 2: not kept.

## A fall met low

- A 200 N shove from standing, to the robot's right: the head met the floor at
  3.90 m/s. Said a crouch of 2 axial units 0.15 s after the shove, 0.32-0.67
  m/s; at 0.25 s, 1.16; at 0.35, 3.29; 3.5 units down, 2.29. The robot's capture
  point is then 0.17 m past the standing sole (80 N: at most 0.05) and 0.79 m by
  0.7 s.
- Foreseen in the robot's law - past the soles, cosh(omega t) to a landing,
  against a leg's reach - the knees leading, the trunk tucked: standing 200 N
  14 -> 11 of 32 met (soft falls turned to 1.05-1.5 m/s), walking 80 N 28 -> 26.
  The robot's step had caught one with the capture point 0.4 m from the centre
  of mass, past the 0.35 m assumed: a foresight early enough to help a 200 N
  fall reads recoverable shoves as falls.

## Jumping

- A hop with no twist throws the robot straight up (the hop's shaper, gone
  since, took its forward speed from a twist): from a chair's seat the robot
  lands on the seat again; up onto one the robot falls at 2.5 s.
- `hop_down_chair` and `hop_up_chair` reach no hop: their phases are not the
  `load`, `throw`, `land` the hop's shaper keyed on, and name no targets; on
  the loop the robot stands on the seat. Not kept: a hop said on the seat (down
  at 3.06 s), with a 0.3 m/s twist (3.50); walked off the seat, 0.15 m/s for 0.3
  s, 6 of 13 - the rest stop stepping in place on the seat, creep 0.07 m/s to
  the edge and walk off at 5.1 s.
- On the robot's loop alone, the hop's shaper left out, `hop` crouches 12 cm,
  throws at 1.24 m/s up, flies 0.15 s and lands standing at 967 N (shaped, 18.7
  cm over the stand where 2.2). The chair's hop as a loop text - a lean onto the
  toes, a throw with the sagittal shift stiff ahead, a soft landing - flies 0.2
  s and lands on the seat's edge: off a seat 0.22 m to the edge and 0.45 m down
  a throw needs 0.9-1.0 m/s ahead, the robot's ZMP in the soles gives 4.9 m/s^2
  for the 0.15 s, 0.74 m/s. Not kept.

## The floor under a sole

- The robot's law read a pitched sole as on an edge, so a sole flat on a ramp
  stood on the heel's line. Each sole's floor is now the sole's own pitch while
  the insole's heel cell and ball cell both press, as far as alike; under half
  `EDGE_RAD` the floor is level. The rug held at 13 of 13 wobbles where 0; level
  floors unchanged to the digit.
- One centre of pressure per insole took a hole's edge under a sole's middle for
  a floor 10 deg up; two cells tell an edge from a floor. Read whole, a level
  floor was 0.003-0.006 rad heel up (the balls of the robot's soft soles pressed
  in deeper) and the pelvis rolled 4.96 deg where 5.05.
- `f * (R.T @ v)` for `(f * R.T) @ v` in the edge moved the robot's roll by
  0.015 deg and flipped the turns' play at one held wobble: a scenario's three
  wobbles are a margin's sample; thirteen (-6e-4 to 6e-4 rad) read the hole 9
  of 13.
- On the 10 deg ramp each sole's floor reads -0.14 to -0.17 rad (-0.175);
  climbing, the robot speeds up, 0.28 -> 1.07 m/s, the robot's height measured
  from one floor for both soles, the lower sole's heel lifted further each step.
- CI installed MuJoCo 3.16.0 against 3.14.0 here: the hole fell at two held
  wobbles and the tree ended at 0.18-0.19 m/s (0.01-0.05 here). The engine is
  pinned to the one measured on; the hole, 9 of 13 wobbles, left the held set.

## The floor ahead

- Up the 10 deg ramp each swing came down early, 0.34, 0.36, 0.19 s where 0.40,
  0.05 to 0.09 m behind the robot's centre of mass (0.10 ahead on a level
  floor), the speed 0.39 -> 1.74 m/s, down at 5.1 s: the swings and the stance
  read one floor height for both soles. Read as a plane through the floor's
  height at the robot's point, pitched as the standing soles stand
  (`modal.under`), the swings land 0.04 to 0.28 m ahead and the robot climbs
  0.33 m; the level walk the same to the digit, the bench unmoved.
- The ramp's top and the stairs' landing were grown 6 m long past their compiled
  bounds (`floor._sized`); MuJoCo culled every contact 0.85 m from the top's
  middle and the robot walked off the ramp through the top.
- At the top a swing ended in the air on the ramp's plane run on, 7 cm over the
  top, and stood at 0 N by height while the other was let go: a sole stands by
  height alone only over the floor felt. Down at 6.5-9.0 s where 5.1.
- Not kept: a sole the robot's law has flat turning the sole's floor at 2 rad/s
  while one cell alone presses - level ground has such windows at every toe-off,
  up to 0.153 s, and the robot's walk went 385 J/m with the knee 20 deg behind
  plumb; the floor bounded by a sole on one cell, at least the sole's pitch toes
  down on the heel and toes up on the ball - the ramp 3 of 3 and 9 of 13, but at
  the hole's lip a sole on one cell is on no plane and the hole fell 3 of 3; the
  same with the bearing point within 20 mm of the sole's end (the ramp's 12-16
  mm, the lip's 29 and more) - ramp 1 of 3, hole 1 of 3; the robot's height
  lowered with a swing past the rhythm's end - down the ramp the robot fell at
  5.0 s where 3.5, and a standing 80 N shove was lost.
- Left: on the ramp the robot's speed 0.6-1.3 m/s where 0.69 is asked; past the
  top the plane run on over the level; down the ramp a swing hangs 6 cm over the
  floor, down the stairs 27 cm, and reaches on only 11 cm (`stride.REACH_S`).
- Down the stairs a swing goes 0.65 m, past the first tread, stands at 0 N by
  height over the floor the standing sole is on, and the other is let go: down
  at 4 g. Down the ramp the robot's soles read the ramp's pitch 0.04-0.14 rad
  where 0.17 (`se2.floored`: a sole's tilt while the heel and the ball press
  alike), a swing hangs over the floor ahead, and on one sole the robot's centre
  of mass goes 0.44 m past the sole, 0.69 -> 1.6 m/s.
- Not kept, each measured: the world's floor under each sole, a ray (stairs
  3.10 -> 2.93 s, down the ramp 3.82 -> 3.19, down the stairs 3.38); with the
  ray each swing ending on the landing's floor over the highest between (stairs
  3.32, down the stairs 3.18, down the ramp 4.09, the robot's walk unmoved); the
  stairs' gaits told (2.95, 3.5); a sole arriving stood by load alone (down the
  ramp 4.32, across the ramp 5.69, down the stairs 3.20); a 20 cm reach (as
  before); the floor's pitch from the heights of the robot's two bearing soles
  apart (up the ramp 9.17 -> 4.46, the hole fell); the ramp's pitch told under
  each sole (down the ramp to the foot, 0.449 of 0.45 m, and down there at 4.49
  s; up the ramp at the crest, 9.25). Told the ramp and the robot's cruise no
  longer drawn on by the robot's going (`stride.cruises`' AHEAD below the going)
  the robot climbs the ramp at 12 of 13 wobbles - drawn on, the going 1.0-1.35
  m/s up the ramp lifted the cruise to 0.99 where 0.63 was asked, and the robot
  ran 1.37 and flew off the top -, but snow went 13 -> 9: on snow the soles
  slide on ahead, 1.0-1.29 m/s, and the centre of mass must follow the soles -
  held to what was asked the robot fell back at 1.5 m/s. The bound's most held
  to what was asked of late, the same; neither surge is a slide - the
  estimator's slip 0.009 m/s at snow's, the standing soles 0.003 at p90 -: both
  surges are the swing's, 3.3 m/s up the ramp. A known floor alone does not
  climb: the robot's landings fall on nosings and edges, and the capture point
  runs on.
- The flight told the robot, the landings onto the treads: [stairs](stairs.md).

## Blind on a flight

Stairs of 0.15 x 0.30 m walked into at 0.69 m/s, nothing told, traced 20 ms a
pass beside the world's floor under each sole (`tools/sim/trace.py`).

- Down: the swing passing the believed floor's level in the air, 15 cm over the
  tread, stands by height alone, the other is let go and the robot drops 4 g
  onto the swing (3.10 s). Held to a load or to lying still instead, the robot
  reached on while the centre of mass ran past the standing sole, 0.8 -> 1.5 m/s
  in 0.3 s, and the hole's 10 cm, which that commitment and drop had held, fell:
  not kept.
- Up: the toes pushed back by the riser's face loaded the sole 85-285 N and the
  sole stood. An insole reads what presses up through the insole (`edge.read`'s
  load as the normal share): right, and not kept - the push of the slick patch's
  5 mm lip had stood a sole on the lip and the robot fell at 3.9-4.4 s, and the
  snow's far edge fell at one wobble of three, a hop off the edge's 4 cm at 1.4
  m/s. Pushed back, the swing held before descending with the robot's rhythm and
  rows waiting, the clearance climbing till the toes were over the edge, the
  heel landing 4 cm past where the toes met the riser: the first riser climbed
  (up 3.0 -> 4.7 s), but the same hold fired at the tree's and the wall's foot
  and at the snow's 4 cm lip, and with the hold a give-up at 0.22-0.30 m of
  raise and a veto on a touch above the robot's soles, the wall still fell at
  6.3-9.0 s: not kept.
- A flight read from the landings - the floor's rise a metre along from one
  landing to the next, the plane ahead the steeper of the rise and the soles'
  pitch -: down the ramp -0.23 where -0.18, with a late swing lowering the robot
  as far as the leg needs the robot went 3.1 m to the ramp's foot (down at 7.63
  s where 3.82), but on the snow the plane read the standing sole behind 3 cm
  over the floor and the sole was let go, and a spin in place lowered the robot
  and fell: not kept. The floor under a standing sole as where the sole landed,
  the plane for the swing alone: stairs 2.96, across the ramp 4.32: not kept.
- Left: on a tread or a ramp the robot's centre of mass runs on past the
  standing sole while the next swing is late, and the swing goes where the
  capture point has gone - two treads on; nothing told, the robot's first step
  down a flight is a drop.

## The takes as scenarios

Each take a scenario judged against the take: [stunts](stunts.md).

## Surety field `out[latent.HELD_TO]`

- Previously `machine.law.surety` and `wbc_surety.c` indexed `out[latent.ZMP]`
  (`ortho.P` offset 67), which in `latent.OUT` landed on `PSI[DRIVE]` and
  pulsed `w_air` to 1.0 every second even during flat walking. Replacing that
  read with `out[latent.HELD_TO]` (`st[TO][ZMP]`) and raising the stride-borne
  floor from `0.38 * w_stride` to `0.53 * w_stride` holds brake sole-chatter
  windows without masking double-unloaded stumbles.
- Paired with an 8 deg forward spine lean in `chair-mount`'s `:vault` and a
  6 deg spine target in `chair-dismount`'s `:place` (`moves.lisp`) plus
  under-seat stereo voxel filtering (`dock.py`), before vs after on the host:
  9 s walk `184.7 J -> 184.7 J`, `z 0.668 -> 0.671 m`, `sr_min 0.860 -> 0.770`,
  `sr_med 0.922 -> 0.914`; loose 5 kg `lodge_chair` pelvis depth `0.197 -> 0.217`
  m, chair tilt `1.50 -> 0.69` deg, drift `0.025 -> 0.002` m; `play_reverse`
  3/3 met (`2.25, 2.18, 2.33 -> 2.34, 2.25, 2.34` m), `tree` 3/3 met (`0.45,
  0.31, 1.22 -> 0.42, 0.30, 0.97` m); `test_scenarios.py` 40/40,
  `test_errands.py` 21/21, `test_chair_seated.py` 5/5, `offered.py chair` 9/9.

## A walk's first push, told by a hair

Laid 0.3 to 0.7 deg to one side the robot fell on the ice in 45 of 73 starts, to
the other in one of 120: a systematic part, not chance. The first step was 7 cm
to one side and 3.5 to the other, on any floor, so the second came down past the
ice's edge or across it.

- `poise.ignited` holds the ZMP till a start's first swing so that the capture
  point comes up to the standing sole, "where that sole stands ahead of it". In
  a stand the two lie within a millimetre of each other: 0.1 deg of heading told
  which was ahead. Ahead, the ZMP was held on the capture point and the robot
  pushed off 0.12 s late.
- Now it is no further ahead than where it brings the capture point to that
  sole: the same rule with nothing to ask, and no constant. On its spot the
  robot is held there as before.

| met, from headings within 0.7 deg | before | after |
| --- | --- | --- |
| ice, of 240 | 193 | 239 |
| hole, of 48 | 34 | 48 |
| ramp down, of 48 | 15 | 29 |
| ramp up, of 48 | 31 | 30 |
| snow, of 48 | 13 | 6 |

The other 25 scenarios of a walk from rest were met as often as before from 12
headings, 9 of them from none: across a ramp, a run onto ice, the slick patch,
stairs up and down, down the lodge's stairs, and three turns.

A start made even is no floor won. Each scene lays its floor's edge at one
place, and what a step meets there is that place's luck. With the edge at 26
places along a stride, four headings each:

| met, of 104 | before | after |
| --- | --- | --- |
| ice | 27 | 31 |
| snow | 21 | 25 |

Ice that begins 17 cm or more further on fells the robot from 67 of 68 starts,
from all 68 before: met at a walk's pace, not at a first step's. The suite's ice
holds by where it begins.

## An edge of the floor not told

The snow fells the robot by its edge, not by its grip. A floor 6 m long, its
friction 0.6, begun or ended at 13 places 2.5 to 3.1 m ahead of a stand, two
headings each, walked at 1.17 m/s:

| edge | 0 | 1 cm | 2 cm | 4 cm |
| --- | --- | --- | --- | --- |
| up, met of 26 | 26 | 26 | 25 | - |
| down, met of 26 | - | 24 | 15 | 13 |

A sole that lands 2 cm low lands on a straight leg. The knee has no room left to
bend into, so the leg vaults: the pelvis goes from 1.7 m/s to a stand within
0.1 s and 5 cm up, the trunk 25 deg forward. Some walks recover in two steps,
the others fall 1 to 3 s later. The robot's walk stands 1 to 3 cm under its
straight legs; a person lands on a knee bent 15 to 20 deg and bends it on.
