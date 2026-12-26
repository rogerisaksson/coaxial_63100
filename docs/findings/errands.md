# The robot's errands

What F and a click send the robot to - a chair, a bed, the door -: the way
there, the dock, the stunt; the scenes themselves in [scenarios](scenarios.md).

## Walked to a thing

- Told to stop, `waits.held_rows` held the stand for ever: the brake's sway kept
  a swing commanded on two standing soles, the robot's doing flipped between
  `brake` and `#201` 3 781 times in 4 s, `sit_chair` held with the stand.
  Holding on the sole off the floor, on the rhythm's gain or a control step
  ahead of now each moved the robot (`walk_turn_right_at_0.69` fell, ice 1.76
  m); the hold unchanged, let go after two of the rhythm's swings
  (`latent.TURNS`): the robot stands in 0.3 s, sits at 3.2 s, rises at 2.7 s,
  the 12 replays whole. Let go only with the capture point inside the soles,
  hop-after-a-stop fell.
- The robot's doing read at the world's passes between the law's: a stand the
  law held came and went at every pass, 596 flips in a stop, the page's arrows
  with the stand. Read at the law's last pass (`se2.doing`), 2.
- A hold let go kept the start: a hop said 2.1 s after a stop, the robot still
  stepping, was let go at once onto one sole (275/0 N) and fell landing at 3 of
  9 wobbles; counted from each hold's own start, 1, after a 38 N push.
- The ice scene's `past 1.8` was the hold's shuffle: told to stop at 1.49 m the
  robot crept on at 0.045 m/s to 1.88 m; let go, the robot stands at 9.0 s at
  1.76 m. The scene's goal is 1.7 m.
- A walk asked of a stand swaying over 0.04 m/s got a stand first and the gait
  1.35 s later (`gaits.heard_say`'s `off_c`); at rest the robot sways 0.05,
  after a stop 0.05-0.16, so every W waited 1.35 s. The sway term gone,
  init_walk comes with the ask, gated still by the robot's posture and loads.
- W held through a scene change: what the robot felt of the chair (`g['_felt']`,
  3 s) outlived the world laid anew and deflected the walk into a sidestep at
  0.29 m/s. Cleared on the reset, init_walk within 10 ms, 0.49 m/s at 2 s; the
  page tells the robot the keys' twist again on seeing the new scene.
- On a scene laid anew (`gym.run_scenario`), the pad's cached `setpoint` held
  the prior twist and swallowed the next W asked at once; cleared on scene
  reset, a walk asked at once begins in 1 ms. `arrows.describe` draws the stop
  mark only on `STOP_DOING` and the going arrow only on a commanded twist.
- Told to stand from a walk the robot goes on 0.70 m and is still 2.7 s later,
  at 0.81 m/s felt whatever speed was asked (0.25-0.69): the robot has the one
  walk (`se2.STOP_M`). A left sidestep moves the robot at the heading plus a
  right angle, 0.12-0.35 m/s, 0.00-0.15 m on after a stop; the back-walk 0.09
  rad off dead astern, 0.05 m on. The errand from the viewport
  (`errand.step_errand`: stood where the robot's stopping point enters the box
  before the dock, the look-ahead on the prop's normal, a turn, a sidestep,
  backing onto the edge) docks the robot at the chair with the heels 0.05 m from
  the chair's edge, seated at 18.8 s, and reclines the robot into bed_rest at 29
  s, surety 0.97. Before the errand: a stop radius of 0.6 m from 0.69 m/s
  overshot the staging point by 0.95 m, and a cone of 0.3 rad flipped the robot
  between walking and turning in place every half second, 16 s round one spot,
  surety 0.36.
- The spasms of the robot's stop: the brake cuts the drive in 500 ms and lets
  the stride go (`a[STRIDES]` 1 to 0 in a law pass) mid-step at 0.5-0.9 m/s; the
  step's rounds, the projection gone, trade what the soles cannot give to the
  arms and head - a shoulder at -294 rad/s^2 (under 6 with the stride held), -99
  deg at 1 168 deg/s. The robot's stand lets the neck go while the rhythm's gain
  falls to 0.05 (the brake's hold reads the gain told, the rest's the gain as
  is): 97 deg at 900 deg/s. The suite's stop (`dock-terminal-stance`) laid on
  the robot's loop - from the lateral crossing every voice's amplitude to 0 on
  the log brake over two bars, the stand at the end, the clock's rate kept -
  meets the 22 held scenes unwobbled and stops a steady walk with the arms at
  the walk's own swing, the neck at 16 deg/s at most, the stride let go at
  0.16-0.23 m/s; but the robot goes on 1.24 m and is still 3.9 s after the word
  (0.72 m, 2.2 s by the same reading), and in the lodge the errands lose to the
  stops by the furniture and to the clock: the chair 66 down and 29 short of 112
  (38, 7), the bed 9 and 52 (3, 4). The robot's clock slowed with the rest
  stalled the last swing, a sole 16-21 cm up for 0.9-2.0 s, 3 runs of 4 down;
  the neck held through the stand cut the runs whose neck spasm is at a stop
  52 -> 22 and moved the trade to the arms (corner stops' median 208 -> 261
  deg/s). Not kept.
- Asked flat on the bed from recline (pitch -3.0, sagittal -2.5) the robot lies
  at -84 deg by 6 s and rolls: yaw 3.7 to 157 deg, the bed's share 1.10 to 0.20,
  surety 0.51, the rise stuck in sit_up; sagittal -3.5 with the arms back falls
  off the bed at 6.6 s. Lying flat waits on the trunk's contacts as the robot's
  support (item 1); mocap: lying down from sitting takes 5.7 s, the hips 0.45 m
  back, the feet from the floor to the mattress.
- Seated on the bed's edge from the errand (the page's recording, 17:56), the
  robot's soles reach the floor and the support flickers between the mattress
  and a sole - the bed's share 0.96, 0.28, 0.99, 0.29, the loads 0 and 98 N -
  and the whole-body step takes the trunk's moment from the right arm: wound 421
  deg on the page, -53 to -362 in 6 s here, the chair the same (-186, -310). The
  robot's shoulders have no range; given a human's (60 behind, 180 overhead) the
  arm pumped within the range (+74 to +157 in 0.75 s) while the flicker lasted,
  and the stop met the arm swing of the robot's back-walk (65 deg back) and the
  standing turn at the dock: the robot fell onto the bed, where without the
  range the robot lay. Not kept. The stagger before the sit: 6 s turning in
  place for a half turn at the robot's YAW_RATE (0.5 rad/s made of 0.7 asked),
  roll 9.5 deg as the turn begins, and the sidestep at 0.15 m/s.
- The door errand on CI's Linux: aimed at the errand's end a stage past the
  door, a room's height ahead at the least, the robot closed on the doorway's
  middle by a room's height's worth a room's height walked, met the post at x
  0.5 for the middle's 0.75 and pushed the post 8 s on Windows, 30 s on Linux (a
  probe on the runner, both Pythons). Docked on the line and aimed at the middle
  the robot's stage (1.2 m) ahead at the least, the robot passes at x 0.72,
  through at 7.5 s, over at 8.8 s on both; aimed the stopping distance ahead,
  the robot swung to x 1.18 at the other post. Left red on Linux: the chair's
  sit by text bears 0.34 of the robot at 7 s on 3.12 where Windows' 1.02 (the
  perch), the viewport chair misses the seat (3.12) or falls at the dock (3.14),
  the bed's lie sits down before the bed and falls at 22 s where Windows finds
  the bed at 21.5 s and sits again at 24: the dock's backing stop and the seat's
  perch, item 1's.
- A human's sit (`tools/sim/seats.py`, the takes Stand To Sit and Sitting on
  Bed): 0.6 s down for 0.45-0.52 legs, the hips 0.31-0.47 legs behind the
  ankles, knees 94-98 deg, the trunk 45 deg forward on the way onto a chair and
  14 back onto a bed's edge, seated within 7 deg of upright, the feet never off
  the floor, the upper arms within 40 deg through the sit and 10 seated. The
  robot's own on the page: feet up 0.26 legs, arms 170 deg, hips 0.04 legs back,
  trunk -31 (the lie's recline). The feet: `impedance.ask` lifts the robot's
  soles by what a prop holds the robot above the legs' asked length. Left down
  (the spring relaxed by that much alone) through the viewport's bed errand the
  right shoulder stayed within -53 to +52 deg where -383 to +99, seated 10 deg,
  soles 98 and 90 N, the bed 0.34-0.41, surety 0.98; the chair -56 to +131,
  seated 15; the robot's sits then against the band: feet rise 0.00, arms seated
  0.3-0.7 deg, descent 0.54-0.59 s, off the band drop 0.38-0.40 legs and knees
  101-102 deg (a seat 0.45 m high on legs of 0.77 m), hips 0.13-0.21 legs back,
  the arms' swing down 54-56 deg. But a seat then bears the robot with the soles
  (chair 0.53, bed 0.39), not off the soles as the scenarios judge a sit, a
  chair's sole loads cross the robot's touch 32 times in 8 s, and rising from
  the bed the robot fell at swing_out. Not kept: the sit is to be laid from the
  takes whole - the hips back over the seat, the weight onto the seat, the feet
  down, the rise.

## Errands from every spot

Every spot of the lodge's free floor, four headings: [spots.md](spots.md).

- The bed's dock a coin's toss (4f886679): the viewport's lie_bed errand lay in
  3 of 11 starts 1e-4 rad apart, before the neck's brake and after; the robot
  backed 39 deg off the bed's normal - `settle` sidestepped the robot past 45
  deg alone, the side's own end at the list (0.15 rad) - and, stopped at the
  edge, was turned the 39 deg back at once and tipped onto the edge. A stride's
  look-ahead in the backing steer, the back ended in `settle`, the sidestep
  entered at the list: the chair's dock 0 of 5. The dock rebuilt since (the
  planner apart, the bed's entry, test_docks).

## The keys that send the robot

- VS Code's terminal took F3 (find next), F5 (debug), F6 (next part) and F10
  (step over) from a page: HUMANOID's F3 balloon did nothing. The keys pass to
  the page now (.vscode/settings.json).

## Spin to walk

The viewport's chair errand after 0.6 s of walking (a probe of the planner's
transitions): tour's 'corner' row fired on the robot's speed, not the approach -
at 6.32 s, receding from the stop at 0.36 m/s in a spin's drift, the row stopped
the robot (stand 7.36 s, walk 7.88), seated at 25.5 s. On the closing speed
toward the stop (`se2.closing`, none receding) the robot sits at 23.7 s; 0.5-1.0
s of walking before the click all sit, 15.6-25.2 s. The brake's wire was chosen
by the phase of the robot's sway (sin of the lateral phase under -0.2), which
read a spin as a backward walk; the wire is chosen by the gait the robot was
told (`active_entry` among the backward gaits).

## An arc in a spin's place

Said an errand from a stand the robot turned in place onto its way before it
went: of 112 lodge starts a verb, 253 of the 311 that ended well set off
spinning, 2.4-2.5 s of each walk (`tools/sim/house.py --parts`, a run's `way`:
the seconds of each kind of twist told while the errand walks). The pursuit is
proportional navigation at a gain of two - the turn told 2 v sin(err) / L, twice
the line of sight's rate - and kept the way's pace while its turn stood at its
most: the circle walked was wider than the one told, and a cone on the heading's
error stopped the robot to spin.

- The pace the turn rounds (`steer.arc_pace`): TURN x L / (2 sin(err)), an aim
  abeam or behind the robot on the tightest circle. An arc is told at that
  pace, from a stand too, wherever it clears the robot's things
  (`corridor.lazy`, `free_floor.arc_clear`); where it meets one, the slower arc
  that fits the free floor round the robot (`free_floor.arc_fits`), no slower
  than a corner's pace; a spin in place where neither is to be had. 336
  errands: set off spinning 253 -> 87 of 311, the set-off's spin 2.5 -> 1.0 s,
  spins a walk 2.0 -> 1.1, sat, lain or out 315 -> 320, fell 8 -> 7, short
  13 -> 9, walked into a thing 14 -> 3, to the stunt -0.02 s (chair), -0.45
  (bed) and -0.63 (door) in the mean.
- The pace held to the turn only where a spin would have begun, the cone's own
  arcs left at the way's pace: fell 8 -> 15, walked into a thing 14 -> 21. The
  arcs told faster than their turn rounds are the ones that meet things.
- Left: an arc set off across the way arrives beside the stage (the door's from
  (-1.3, -0.4) at 3.14 rad 0.27 m aside, 33.5 s to the door for 12.8), and the
  robot still stops at its stage, turns in place onto its dock and treads back:
  8-13 s of each errand.

- The bench's spot at (-2.5, -1.0) is the lamp's own place: the robot was laid
  standing in it, told to spin and held 40 s - 9 of the bench's 13 shorts and
  3 of its 8 falls. The lamp counted as furniture (`house_watch.furnished`),
  27 spots are left, 108 starts a verb; over two ensembles of them (headings
  as laid and turned 0.5 rad, 648 starts) 641 end well, 6 fall, 1 is short:
  two falls within 3 s of setting off and three at a brake, each where the
  twist told crosses from one gait to another.
- The door's slant (above), its cause: inside the door's cone the aim is the
  throat, so the way is a straight slant that meets the stage's depth on the
  cone's edge, 0.27 m aside a tolerance of 0.17, neither on its track nor
  flowing in. The aim led onto the dock's normal no nearer than the stage:
  that errand 33.5 -> 11.9 s and the door's errands 2.5 s sooner in the mean
  (155 sooner, 62 later of 317), but of 324 starts 322 -> 319 out, fell 2 ->
  4, short 0 -> 1. Not kept.
- An arc swung on the side the robot turns to where the room round it fits
  none (a circle clear by its radius, its centre abeam): set off spinning 168
  -> 98 of 646, no sooner at the stunt (+0.47, +0.14, -0.32 s), fell 6 -> 9.
  Not kept: the spins left stand where the turn has no room.
- The robot's turn onto its dock asked each pass it settles (`dock.turns`)
  sifted its hundred things anew each time, and the swirl of a straight leg
  likewise: sifted once a look, the turn's ask 0.36 -> 0.20 ms on the robot's
  eyes, the errands' passes the same bits.

## The stage at the budget

`route.staged` took the middle of the first free run along the dock's normal:
the chair before the table staged 0.45 m out and the viewport's click perched
the robot on the seat's corner (pelvis 0.742, sure 0.48); the stage is the run's
point nearest the budget - the robot's stop and the turn's stride,
`dock.docks`' d_most - 0.70 m there: seated 0.586, sure 0.95; the lodge's start
sits either way (16.6, 17.6 s). In the open the two are one point.

## The dock as the thing faces

Told to sit at the lodge's low chair (the west wall, facing +x) the robot walked
to (-2.27, -1.18) beside the chair and shuttled 30 s (recordings 212533,
212600): the room's dock, a chair facing -z, laid on one facing +x - every
prop's R is I. A chair faces away from the back (`affordance.faced`), the dock
the chair's own edge that way (`affordance.support`, `errand.lay_errand`): dock
(-2.47, 0.00), stage (-1.30, 0.00), seated at 23.6 s; the 0.45 m chair's docks
unmoved.

## The robot's way to the door

Told the door after rising from the low chair the robot walked a straight line
at the doorway's middle - the door's errand planned no way - across the bed's
foot, tripped and fell (the page). Every errand walks `route.planned`'s way to
the stage, the door's 1.2 m inside the doorway's middle, settles there facing
out and runs out on planned corners - no curve: the push through the yielding
door is contact, and the curve's near tracking fought the opening panel's shove
and wedged the robot on the post at 0.92 rad for 24 s. The grow round the
robot's things is the figure's (`figure.WIDE_HALF`, the hips row of BODY,
0.165 + the map's half cell): RADIUS_M 0.3 grew the 0.05-half posts 0.4 m and
shut the 0.9 m doorway - no way through existed, which is why the door ran
hand-aimed. The robot's planner watches the way (`errand._watched`,
`planner.WATCH_S`): the rest is replanned where a thing the robot holds bars the
way (the walk's `cornered`, the run out's `out`), a new way only where the old
stops existing - a stale way from the low chair fell the robot at 37 s; with the
look the robot stood, replanned and left; the leading blocked run (the robot's
own cell inside a grown disc docking) and the stage's cell are the robot's to
stand in; checked, the two cells replanned the robot mid-stride, a perch on the
chair unsure (0.48) and a fall at the door. The door is a thing of the robot's
map at the live pose (`route.blocked`, no door exception): closed, no way out
exists and the fallback straight line is the push; held out of the map, the
robot ground the panel onto the 1.92 rad stop, and the panel's spring flung the
robot at 1.66 m/s onto a thigh. A mover wakes: a box's swell grows by the
mover's floor speed over a look (`registry.boxes`, LOOK_S) - the hairline
corridor beside the swinging panel opened and closed with the panel. From the
low chair: seated 22.4 s, risen, round the bed 0.41 m clear, out past the line
at 19.6 s; from the start 12.5 s; no falls. Open: charging the closed door
walking (the page's click mid-walk), the panel sweeps 0 to 1.92 rad in 0.8 s and
the panel's edge wipes the robot - hinge left, the edge crosses the lane at
omega r - out at 1.12 m/s askew, and the brake fells the robot at the deck's
rail; the push belongs to the somatic shove
(`splice-somatic-object-interaction`, the Schlesinger transport, TODO 16), or
the robot's lane the hinge's side where omega r is small, the hinge the fixed
point of the panel's move between looks.

## The robot's dock solved from the thing and the turn

From the stage a stride past the stopping distance (1.17 m) the robot turned
0.56-1.25 m off the face and backed 0.61-1.33 m (12 starts). The robot's turn in
place pivots on the soles: from still with both bearing alike, left on the balls
0.10 m ahead, right on the soles' middle; mid weight-swing - 1.0-1.5 s after a
walk's stop, 349/4 N to 153/153 - anywhere from 0.44 m behind to 0.28 ahead. The
robot's run-out is the speed over STOP_M / WALK_SPEED, a stride at least: capped
at 0.87 m the robot ran 1.17 from 0.92 m/s onto the bed. `dock.docked` stages
the robot the least out the measured turn clears each thing by height
(`footprint`), the map grows each thing by the robot's lateral reach per band
(0.17-0.38 m, was 0.215 for all): 12/12 sat or lay (11/12 before), 0.09-0.52 m
off the face after the turn, backed 0-0.52 m.

Under the robot's eyes a dock is laid at the map's resolution. F walked up to
the lodge chair from 49 starts (headings and walks about the test's own,
`tools/sim/offered.py`): 43 sat, 6 stood where they were for the errand's 40 s.
`dock.docked` answered no dock on each of the errand's four asks (3.7-6.0 s) and
the errand ended: the loft's face 0.197 m beside the seat (x 2.00) is told from
x 1.80-1.90, a first look's seat 0.05-0.13 rad askew, and in truth the dock
clears the loft by 1-4 cm; the 43 were docked by a first look's sparse map, and
their own later maps laid none either. A lump of voxels' box over-covers it by
up to a voxel a side (`voxels.Map._pieces`): the errand's last ask, before it
gives a thing up, takes each other thing drawn in by that (`furniture.slack`,
`dock.docked`), its turn there judged where the robot stands (`dock.turns`): 49
of 49 sat, the 43 to the bit as before, the six in 18-34 s. Taken at every ask
it led three of nine 0.2 m past their stage, seated 14.5 s later. A seat between
two walls docks as told from 0.50 m a side, with the slack from 0.40 m, no
narrower (`test_docks`).

## The robot's wayfinder apart

The robot's dock, way and watch are `machine.way.planner`'s, in
`python -m machine.way.planner` on the robot's page (`machine.way.planner.Here`
in a run off the page, one process a relay baton). house.py, 112 starts a verb:
the chair 28 of 39 offered sat (34 before), the bed 20 of 25 lain (20). The
robot's stage cleared from one arrival lies 0.22-0.45 m out (all five: 0.45).
Walking at a thing the robot's swinging foot reaches 0.32 m ahead, 0.24 across:
the text's funnel opens before a thing's face from the robot's hips up only. The
lodge's chair stands 1.03 m off the table's edge, the robot's stage 0.58 m off
the edge.

- The robot's corners rounded (33ab34aa, `route.rounded`): each of A*'s corners
  on the widest arc the map's free cells and the robot's legs give, the turn
  told round the arc, a stop only where no arc of the slowest walk fits: 59 of
  the lodge's 60 corners, where a B-spline through the same plans fitted 3
  of 56.

## The chair: square onto the seat, the hips held off the seat

The seat's touch on the lighter pelvis (66b0efd0) kicked the robot's trunk into
a roll the cross-fade let stand: the cross-fade gave the pelvis's list and turn
the limbs' post-contact gain (the suite's `post-contact-limb-gain-db`, -24 dB on
a rigid seat), the roll held +5.3 deg, the left fist hung 23 mm over the seat as
the palmar row came due (4.12 s) and landed 0.16 s after the right, and the
robot's vault lifted on one fist: turned 10.5 deg, sat 6.6 cm aside, too far for
both fists to scoot the robot up. The pelvis's list and turn kept at the rest's
spring as the seat takes the robot (as in `_pendulum`, which turns the pair):
the roll near 0, both fists within 1-3 mm of bearing at the row, the robot
seated 6 mm aside, turned 2.1 deg. Rising, the dismount's vault folded the
robot's hips from the vault's start (8b9ea73e): the pelvis slid on the seat
still bearing 0.87 of the robot, where the kernel's egress slides the pelvis
bearing 0.55 at most, the fists came off the seat, the scoot stalled 11 cm out
and the robot stood on one foot and fell. Held as at the last green run, the
robot's arms unload the seat first (0.08 to 0.49 a palm, the pelvis still) and
the robot stands, the soles 1.01 a second on.

Open: on Linux's bits the rise still ends off the robot's soles (stand 4.04 s,
soles 0.00). The robot sits 2.1 deg turned: the right fist meets the seat at
0.19 m/s (green 0.13, the trunk straightening 22 deg under the seek and lifting
the shoulders) and rebounds, so the vault lifts on the left; the thighs leave
the seat's edge 12 ms apart, the dismount ends on one foot's impact, the law's
step comes lopsided and the plant's latch, pulled to the program's end
(8b9ea73e), reads the impact (sagittal shift -3.19 where green settled at
-2.12): the robot rocks foot to foot. The mount's outcome flips within 57 ms of
the release (4.13 s draws the robot back, 4.18 and 4.60 s hang the robot): both
vaults are open-loop programs, and closing the vaults on what the robot senses -
the centre of mass past the fists, both feet bearing before the law latches - is
what is left.

Sat by F under its own eyes the robot fell or slid off the lodge chair within
3 s of `seated_crossfade` in 11 of 43 walked-up sits, the test's own start among
them; without eyes 21 of 21 held, rose and walked on. The seat's top is told
1.2-2.9 cm high (0.482-0.499 for 0.47). Told -3 to +3 cm off without eyes, 2,
16, 19, 21, 18, 5 and 3 of 21 held; its edge told 3 cm near cost nothing. The
sit seeks its seat now, 21 of 21 at each: [seat](seat.md).

## Tour seat rises and lying-on-floor errand refusal

- `HouseTour` (`machine.way.tour`) fired `rise_chair` and `rise_bed` on fixed
  elapsed seconds while walking; gating rises on `seated` / `bed_rest` with
  prop support and playback done, plus balanced bilateral chair dismount in
  `lisp/humanoid/suite/moves.lisp`, clears 3/3 chair and bed tour steps across
  -1e-4, 0 and +1e-4 rad (sole load >= 0.85, 0 falls, `test_floor`).
- Told an errand on the floor the robot stands first and starts from standing
  ([kept](kept.md)); a twist still scoots it (`test_floor`; [floor](floor.md)).
- World-truth `house.on_bed` checks pelvis, head, feet and toes over the active
  mattress (`bed`/`bed_mattress` via `mj_name2id`) within 30 deg of the long
  axis (`LENGTHWISE_TAN = 0.577`) and 0.0 N floor load; in `offered.reached`
  and `test_errands`, 9/9 `offered.SPREAD` and 3/3 multi-pose starts (`lodge`,
  `csv_rec`, `south_face`, 5 wobbles each, 24/24) lie lengthwise (17.8-33.5 cm
  lateral, 20.3-25.8 cm longitudinal margin, 0.1-14.3 deg off axis, 0.0 N floor)
  and rise to `stand` (322-330 N, surety 0.95).
