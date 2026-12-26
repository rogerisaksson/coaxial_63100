# The robot's errands from every spot

`tools/sim/house.py`: the lodge's free floor at a 0.6 m grid, 0.45 m clear of
the furniture, four headings, the chair said as F does (`gym.offered`,
`gym.chose`); of 120 the chair is offered at 58.

| the robot's way | ok | down before seated | down seated | down rising |
| --- | --- | --- | --- | --- |
| straight at the chair's normal | 4 | 36 (16 into the chair) | 12 | 6 |
| round the furniture, still at each turn | 21 | 14 | 7 | 16 |
| the same, measured again (6 short) | 21 | 9 | 7 | 15 |
| walked through where a curve fits the robot's arc (5 short) | 23 | 10 | 7 | 13 |

- The robot's way (`route`): A* on the map's cells, the furniture grown by the
  robot's radius and a cell; the way sets off within 26 deg of the robot's leg
  (the walk's arc, 1 m round, a cell off the arc); the robot stands still at
  each corner and plans the rest from there. Turned mid-rhythm the robot's feet
  met and the robot went 0.4 m back into the chair. Docked 2.9 cm along the
  chair's edge and 0.054 rad askew at the median, in 19.4 s.
- Walked through (`route.planned`): a convex corridor round each of A*'s
  segments, carried past the corners by the tangent of the robot's arc and a
  stride, the corridor's half-planes at the nearest blocked cells (a cell's face
  where the whole segment lies beyond the face); in the corridors a clamped
  cubic B-spline, a knot a stride, the spline's acceleration within
  `WALK_SPEED * YAW_RATE`, the last 1.23 m straight; a solve 0.31 ms median
  where one fits, 12.6 where none, a plan 1.1 ms median, 29.9 most. Bent past
  the robot's arc or none found, the corner stays a stop: a curve fits from 2-3
  of the 27 spots whose way turns (the chair's 20, the bed's 7), the chair's
  slot from above tighter than the robot's arc. Held by the robot's heading, a
  0.5 rad step turned the path's chord 0.32 rad in 1 s; on the arc's twist the
  path turned 0.33-0.40 rad/s, a median 0.17 rad behind the heading; walking a
  curve the robot kept within 0.05-0.33 m of the curve, the chair from (-1.9,
  -1.0) seated and risen where the robot fell, docked in 17.7 s where 27.3. Off
  the bed's curve the robot's stop drifted 0.8 rad off the heading at 0.87 m/s
  and threw the robot, the bed's falls 4 -> 5.
- Said from every spot (`--said`, 28 spots x 4 headings, the lamp's post kept
  clear): which spot falls is chaotic in the robot's start - a heading 0.4 mrad
  off 3pi/2 sat where the exact value fell -, a change in the robot's loop moves
  110 of 112 rows, and the chair's tally spreads about 5 of 112; a difference is
  judged with each heading also +-2e-4 rad (336 runs).
- The dock's turns fell the robot on the loft (x >= 2.0, the loft's top 0.75 m,
  0.28 m beside the seat, a ground of the robot's own to the referee): the
  robot's right fingers on the loft's edge, turning at 0.1-0.2 m/s 0.13-0.21 m
  past the dock's line where the stop left the robot. A half turn in place on
  the open floor creeps the robot's centre 0.45-0.58 m in 9-9.5 s, the hands
  0.65-0.74 m from where the robot stood; at half the yaw rate 0.65-0.80 m in
  13-14 s - about 0.05 m/s turning with the robot, not the spin's cruise
  (zeroed, 0.43-0.54 m).
- The robot's turn in place a spin apart (`spin_left`, `spin_right`: the robot's
  reverse gait's stand, the turn's stepping and stance width; a twist under 0.05
  m/s ahead walks by the spin, `se2.GAIT_BOXES`): a half turn creeps the robot
  0.18-0.19 m, the hands 0.34-0.38 m from where the robot stood; the stance
  width the reverse gait's, 0.33-0.36 m. Wobbled from every spot (336 runs a
  verb) the chair 228 where 215, 84 down where 101, the turns' falls 20 -> 2;
  the bed 296 where 294, short 1 where 14, 39 down where 28 - corner stops.
- The robot's sidestep entered on the predicted stop, as left: entered on where
  the robot stood, the sidestep flipped in and out every pass at 0.13 m off the
  line (the dock's tolerance 0.125), the robot's dock 4 s longer.
- The robot's stage before the chair: the middle of the free run on the chair's
  normal, 0.5 m where the table leaves 1.03 m; the robot's back-walk's 0.05 m on
  and the robot's sidestep's 0.15 counted in the stops.
- The sit fired while the robot's rhythm still ran lowered the robot on one
  sole: fired once the robot is still, the falls seated 17 -> 7.
- Laid at the dock, the sit and rise hold 8 of 50 within 6 cm, 5 cm further and
  0.1 rad (4 before), 12 of 21 within 3 cm and 0.03 rad; 5 cm further the robot
  never sits. The rise's lean tips the robot's pelvis 22-25 deg ahead and the
  trunk 9-27 back, the head 71-98 back (the neck then let go while seated;
  braced seated as walking since, [seat_rise](seat_rise.md)), the centre of mass
  10 cm further behind the soles; held, the head follows the trunk and the trunk
  still goes back. The suite's lift-off at 0.82 of the robot on the soles is
  waited for (`ortho.SOLES`).
- The turn of the robot's pelvis kept sprung while a seat bears the pelvis
  (`posed.SEAT_HOLDS`): let go, sat 3 deg askew the pelvis turned 0.05 rad
  in 0.1 s and lifted a sole.
- The bed by the texts from every spot: 10 of 52, 16 down. The bed's lie let the
  robot's arms go: lying back the shoulders turned 260-500 deg, the step's
  reaction masses. Held as in the suite (`arms_held`), lying back -22 to 14 deg,
  the bed bearing 0.72 of the robot: 17 of 52, 4 down, none lying. Left: the
  robot's rise from lying, 29 of 52 still lying 12 s on - sat up by the text the
  robot's back stays on the mattress, the step holding each bearing point still
  in three axes, away from the mattress too.
- The viewport's bed errand on the spin: lain, the robot's pelvis 0.33 m onto
  the mattress past the edge, both soles at 0 N; F's rise plants soles that
  cannot reach the floor and holds in `sit_up` at surety 0 for 7 s. Lying back
  the robot slides off the edge 12 of 336 wobbled runs, the pelvis's contact
  coming and going, the feet on the floor.
- The sit begun only docked within the dock's tolerance and the robot's list,
  the robot's sidestep onto the line: wobbled on 99e87de4 the chair 79/237/20
  (fell/ok/short) where 77/232/27, the bed 21/315/0 as before.
- A corner turned on the spin, replanned a stride before the corner instead of
  braked to a stand: the chair 291/33/12 where 83/233/20, the bed 43/286/7 where
  23/313/0; the robot spins in from the walking speed.
- The robot's seat seen from the estimated soles against the room's props: the
  root's estimate drifted (-0.029, +0.104, -0.022) m over an errand, the soles
  the same to 1 mm, the seat seen 2.2 cm deeper than the seat stood; a thigh met
  the seat's edge, the pelvis 2 cm over the seat, and the trunk straightening
  tipped the robot off. Laid at the errand's own start (0.133, -0.025, -0.015)
  the robot sat. The robot's soles about the root placed where the props are
  read: the chair 46/268/22 where 57/265/14, the sit's falls 16 where 27, the
  bed 18/318/0 as before.
- Lying back on the bed a sole left the floor, read as a stride, and the neck's
  own hold let go for 0.36 s: the robot's neck flexed 64 deg at 1034 deg/s, the
  head to 84 deg. A sole up while the bed bears the robot is no stride: the bed
  wobbled with the rise, neck median 932 -> 152 deg/s (recline 296 runs -> 42),
  head 898 -> 354, fell 55 -> 41, held 315 -> 320, risen 97 -> 93; the chair the
  same to the bit. Held through a sit too, the robot fell off the seat in the
  chair scenario (6.85 s): the sit's coupling stays.
- The robot's stop braked over 0.5 s: the stop's plan reached 0 m/s while the
  robot walked on at 0.6-0.85, and one landing took 0.85 to 0.10 m/s in 0.2 s -
  the trunk 13 deg ahead, both arms 27 deg (atan of the 5 m/s^2) at 280-344
  deg/s. Braked over a stride of the walk's 0.9 Hz, scaled by the speed, no
  shorter than the stand's 0.5 s: eight stop phases the trunk 1.8 deg at most,
  arms 118 deg/s, 0.81-0.93 m to a stand (STOP_M 0.87). Chair wobbled with the
  rise 149/171 fell/risen where 165/141, the arms braking 60 runs where 232; bed
  33/69 where 41/93. A fixed 13 deg lean back in the brake: the chair 207 falls;
  the arms held stiff: not kept; a stride's brake on a turn in place: the
  robot's settle and turn fell 41 more.
- The rise's preload on the suite's exponential-fast curve, paced to the robot's
  springs, took 575 ms with the bend at the start; on a minimum-jerk
  deceleration the preload keeps the suite's 350 ms (manifold_handover.lisp).
  Chair wobbled with the rise: fell 149 -> 114, risen 171 -> 206, held 268 both;
  trunk p90 698 -> 631 deg/s, arms 478 -> 424; the bed the same to the bit. The
  chair a hair off rises 4 of 12 offsets (0-1 mm) on either curve.
- The robot sat on the chair's edge and slid off: the descent ran on the
  sagittal spring of the robot's stand (300, 3.1 rad/s) though paced to the
  rest's (1500, 6.9): the centre of mass ended 2.1 cm behind the planned 3.48
  cm, the hips 2.8 cm further back than planned, a thigh on the seat's edge 8.5
  mm before the buttocks met the seat, and the robot rolled 30 deg off the edge.
  The descent's targets held at the robot's rest springs: 3 mm behind, both
  buttocks bear (maneuver._envelope). Chair wobbled with the rise: fell 114 ->
  56 (seated 20 -> 5, rise 62 -> 19), held 268 -> 286, ok 206 -> 267, trunk p90
  631 -> 456 deg/s. Landing the robot's thighs clear of the edge instead: the
  seat bore 0.37 of the robot (DODs red); the trunk 9 deg back for the seat's
  share: 12 sits of 58 fell.
- The referee felled the robot on the loft beside the chair, 0.75 m up: 25 of
  the 33 errands that fell on their way, the right hand 17 of them, and the
  robot's law let go as the robot stood. The robot's ground counts under the
  knees' height over the floor (`referee.fallen`, `wbc_pass_paired`): chair
  wobbled with the rise fell 56 -> 28, held 286 -> 306, ok 267 -> 292; the bed
  the same to the bit. Of the 33, 9 were falls: hands on slab_a 7, stair4 1,
  pelvis 1.
- The bed's rise stops in sit_up because the robot's lie rolls flat: reclined
  0.5 rad (the text's -1.0) on a bed bearing the hips 0.15 m behind the ankles,
  a sole lets go and the trunk goes on to 1.6-1.75 rad, the pelvis 0.14-0.3 m
  into the bed. Flat, the robot's upper body pulls 6.05 kg m about the hips
  against the hanging legs' 2.84: sit_up asks +1.0 and stays at -3.24 for 5 s.
  Reclined 0.38 rad, the robot's centre of mass at the pose's (`seated.com`),
  the robot rose 108 of 336 (69), stopped 161 (234) and fell 67 (33): lain so a
  knee kicks to 151 deg and the pitch rocks -0.6 to -1.7, sit_up threw the trunk
  3 rad forward. Not kept; neither the robot's height held at the sit's (rose 3
  of 24, rolling), nor the suite's patches: the suite's sit lands the robot's
  pelvis on the bed's edge (22 of 24 fell), the suite's wake from the text's lie
  felled 15 of 24.
- The chair's rise throws the robot's head: sat, the neck 3-30 deg and the head
  2-4; the lean's first 120 ms take them to -49 and -88 deg at up to 1 322 deg/s
  (the head's drive held at the -0.85 rad stop), the thrust the robot's neck 85
  deg back at 1 477. The robot's neck braced through the sit too, 58 errands
  fell 10 where 2 - 6 in the thrust - and the neck's median 1 356 where 1 187:
  the lean's and thrust's centre of mass is asked of the robot's head.
- Lain on the bed, what holds the robot's rise there: the ZMP held to the
  robot's support (`stance_hold`), the centre of mass is asked 0 across (W_COM)
  and the robot rises none of the way; let go in the plant and sit_up the robot
  rose 14 of 24 (7) and fell 9 (4), the neck at 842 deg/s (194); paced as the
  suite's rise (latched, 1.65 s up, the chair's lean, hand-over and drive), 8
  and 12. Lying, the robot's soles aloft are asked 0.13 m from the centre of
  mass (the text's sagittal -1.5): the legs fold till a hip is at -2.22 rad,
  past the -2.00 stop, and the stop shrinks the robot's whole ask to 0.05-0.13
  (`scale`); asked out at the floor (-6) the legs hang, hips +0.3 to +0.6, and
  no sit-up comes. The hold of the robot's back let go once the row would lift
  the back (the residual up, in `_rounds`): the paced rise stood 2 of 4 in a
  probe, but in the robot's step bed 6 of 24 (8), chair 49 of 58 (53), the trunk
  p90 453 -> 266. The robot's arms counted as supports (`touch.ABOVE` leaves
  them out): 0 of 4 stood.
- The bed's rise with the robot's ZMP let go, 24 errands: latched and 1.65 s up
  12 rose, 12 fell; then the chair's lean, hand-over and drive 6 and 10, 8
  waiting on the soles; the back's hold one-sided only while the ZMP is let go
  11 and 10, the chair 48 of 58 and 7 down (53, 2) - the chair's rise lets the
  ZMP go too, and the seat left the robot in the lean. Not kept.
- The chair's rise with the row of the robot's momentum off: the neck 896-1273
  deg/s (955-1632), the head 1146-1421 (1146-1524) - not what throws them; the
  neck was let go while seated and the lean whipped the head (braced seated
  since, [seat_rise](seat_rise.md)). The depth of the robot's sit on the seat
  (pelvis 3.4-13 cm behind the feet) does not follow the dock: every sit met the
  seat at 0.190 m and began 0.129-0.142.
- A rise counted up as the robot stood counted falls a second later: up held
  REST_S (`house._goal`), main from 120 spots and headings, the chair 91 ok and
  21 down - 15 after standing, the robot's centre of mass going on at 0.3-0.44
  m/s past the soles into a 0.41 m stagger -, the bed 27, 9, and 84 stuck in
  sit_up.
- Lain on the bed the robot's surety field read the tilt past the asked pelvis
  pitch, 0.87 rad, as a topple: surety 0.03, and the field's brace stood in for
  the step's answer through the rise - the trunk asked 2.3 rad up moved none:
  the stalls in sit_up. Counted from lying flat while borne (`surety_field`):
  the bed 74 ok, 34 down, 12 stuck; the chair 89 and 24 (91, 21), wobbled 360
  runs 262 and 77 (262, 74). Not counted at all while borne, 68 and 39: past
  flat, the brace's tuck holds the robot on the bed; unbraced the lie's recline
  rolled the robot back over the bed, the trunk to 3 rad.
- The robot's arms' reach as the chair's counterweight, both 0.45 rad ahead as
  the suite's descent has them: 58 errands 41 ok and 13 down; let hang again as
  the seat settles the robot, 49 and 5 (53 and 2 by the old count). Not kept.
- The robot's arms as supports (`borne`, a bearing arm's hold let go in the
  step): 58 chair errands 42 and 13 down where 46 and 9, the bed 8 and 4 where 7
  and 4; on the surety's fix the chair 39 and 17, the bed 6 and 16 where 13 and
  8 - a hand that met the seat or bed as the robot rose was held there. Bearing
  only while the robot's reach is asked back, asked back to push the robot up: 3
  of 24. The swing of the robot's arms rolling the robot onto a side first: 2
  of 24. Not kept.
- The robot's ZMP let go while the bed bears the robot (texts), on the surety's
  fix: the rise's plant and sit_up 10 of 24 (13), the lie's recline and rest 52
  of 120 and 56 down (68, 39), the rest alone 41 and 63; the robot's soles aloft
  at rest on the floor while anything bears the robot (`swing.rested`) 45
  and 52. Not kept.
- The suite's bed played (`patch-supine-mattress-sleep` less the gate,
  `patch-wake-and-stand`): the suite's sit lands the robot's hips on the
  mattress's edge, 0.13 m behind the soles, the soft edge bears 0.22 of the
  robot then none and the robot tips forward off the feet - 0 of 23; docked at
  the edge the bed's side takes the calves, 17-59 N, and the robot never comes
  down - 0 of 24. Sat up, the chair's lean, thrust and stand from the bed's
  edge: 44 of 120, 69 down - the robot's soles never take 0.82 of the robot, the
  hips 0.3-0.5 m onto the bed.
- Said from every spot (120 runs a verb, risen and stood 3 s): the chair 89, 24
  down; the bed 74, 34 down; docking 19 s; a curve through a corner fitting the
  robot's arc from 2-3 of 27 turning ways; the robot's arms spasming at the stop
  in 60 chair errands of 336 (a stride's brake; 232 at 0.5 s); the chair's sit
  held laid at the dock 30 of 50; the bed's rise 69 of 336 after the stride's
  brake, 93 before.

## A turn begun on the wrong sole

Told to lie on the bed from the lodge's (0.5, 0.8) facing 90 deg and from 48
starts up to 1.5 cm and 1.7 deg off, where 1 of 36 spread over the lodge falls.

- 19 of the 48 fell and 25 lay down within 32 s: the robot rounds the bed's
  corner, stops along the bed's edge up to 0.47 m past its stage and turns in
  place there. Begun under 0.25 m from the edge 13 of 14 such turns fell, the
  left foot on the bed's frame, from farther none of 18.
- The errand opens with a turn in place to the left, and that turn threw the
  robot off its way. A turn in place lifted the right sole first either way
  round: the inner one to the right, the outer one to the left. From still on
  the open floor 2 of 15 past a quarter turn to the left fell, 2.05 m astray at
  the most; to the right none, 0.12 m. With the inner sole lifted first
  (`gait_rows.start_mode`) none of 24, 0.14 m; after a walk its end's farthest
  0.05 m off its middle at 90 deg where 0.11, 0.13 at 135 where 0.18, and as
  before at 180.
- With nothing else changed none of the 48 fell and all lay down, 21 s at the
  median, the nearest stop 2 cm further from the bed than its stage where 0.47
  m nearer.
- The stage lay a stop's spread (0.13 m) out for an arrival head on and none
  for one along the edge, where stops miss by 0.08 m (sd) over the lodge.
  Counted from every arrival (`dock_laying.Laying.turned`, `dock.staged`): 0.42
  m where 0.35, and the bed and each seat docked as before from all 27 spots.
- Where no turn as measured clears its things (`dock.turns`: from 0.22 to 0.38
  m off the bed by how far and which way) the robot treads along its dock's
  normal to the nearest place where one does (`standing.clearing`,
  `standing.room`), else walks to its stage anew, and turns as it stands only
  there. From still 0.17 m from the bed's edge and along it the robot was on
  the bed's dock in 8.3 and 9.8 s at the median, where its way was asked anew
  and none came in 16.
- That rule's own faults, from a chair's start 0.35 m aside of its line:
  trodden out alone, where another thing hemmed the robot further out, 5 of 24
  never came, their treading out and settling 1000 times a second; given up
  where no turn cleared, 20 of 24 sat; either way along, and turned at its
  stage, 24, and 24 from a second such start, where 23 and 23 with the turn's
  sole alone.
- Turned as it treads, out and back onto the dock in one movement, the robot
  fell 2 to 7 of 24 by seven laws of its heading and rest, and from still
  beside the bed 11 of 36 - and 9 of 36 with the bed taken away: the tread
  fells it, not the bed. The robot's centre goes aside over the sole it stands
  on while the other lands up to 7 cm short of its aim; told no speed aside it
  comes 5 cm in 5 s. Not kept.
- A stop told an errand as the robot trod was dropped (`se2_gaits._heard_for`),
  and one told in the brake before a tread to come (`steer.tell`): a step out
  ended so drifted 0.1 m/s back to the bed, none of 7 came on; one chair start
  trod on 32 s, its time out, and two of the 48 stood docked 16 s, treading.
- Every phase of an errand names what the robot's body does in it, how long it
  lasts at most and where it goes then (`phases.Phase`), and the body is told
  in one place (`phases.entered`): 22 of 25 had no clock. Nothing about the
  robot changing, no phase comes round again: an errand at its stage with no
  turn that cleared asked its way, was told none and stood there again, six
  phases in 10 ms, and one placed askew went from its dock to its settling and
  back. One whose phase changes more than `phases.FLIPS` times in a second is
  given up in words.
- All of it: none of the 48 fell and 48 lay down, 20.4 s at the median and 23.0
  at the most, no foot on the bed; the lodge chair's 24 near starts sat, 24.0
  s; over the lodge from 36 starts each the bed was lain on in 36 where 35 and
  a chair sat on in 36 where 35, the door gone out of in 18 of 18, from 0.1 s
  later to 1.1 s sooner at the median.
- The rise from the bed is no surer or less sure for it: lain down by F's
  errand from 36 starts each and told to rise, 32 stood on main and 31 here.
  Two sit-ups alike to the third second, the hands bearing 0.21 of the robot in
  the one and 0.09 in the other a second on, part there: the one is past
  upright at 7 s and falls over its knees, the other stands. One such rise a
  platform was what `test_errands` judged, red by that platform's draw: on
  arm64 the start judged there stood on main and fell here. Judged of nine
  since, lain down on from all and stood up from six at the least. Set beside
  main by `offered.py --against` the figures were this tree's twice, the probe
  having opened its own tree's machine as it loaded; a test holds the five
  probes that take another tree to that tree's own code.
- Left: what `body/footprint_rows.py` holds of the robot's reach is older than
  its gaits: laid anew its walk's reaches differ by up to 0.185 m and its half
  turn's spread to the left is 0.14 m where 0.10. Not laid here: every dock and
  way is staged by it.

## A gait changed in a hurry

48 errands over the lodge, a third each to the bed, a chair and the door: when
the robot's gait changed, and who said it.

- 141 gaits lasted under 0.1 s, in 31 of the errands; 14 had five changes in
  half a second; 29 turns in place were told at 0.4 m/s or faster.
- The steering began a turn in place by its aim off the heading the robot holds
  and ended it by its aim off the body, up to 0.4 rad apart at a walk: told a
  turn and an arc by turns with nothing moved between. Begun only where its end
  is not met already (`steer.turning`): 141 -> 109 and 29 -> 13.
- A far aim past a corner and the near one straight ahead were chosen by turns,
  a turn in place told for the one and ended by the other: it turns for a far
  aim only where it cannot walk onto its way's own (`corridor.step_walk`).
- The gait was a walk's or a turn's by one border, 0.05 rad/s, and the turn an
  aim's pursuit asks crosses it with the sway. A turn's gait lasts a step now,
  with none asked too (`governed.gait_for`).
- All three: 61 gaits under 0.1 s, 31 of them a walk's between two turns; 3
  errands with five changes in half a second; 8 turns in place at 0.4 m/s or
  faster. As soon at the stage start by start (-0.03 s +- 0.09), none fallen of
  48, as before.
- The brake a fast walk takes before a turn began and ended at one pace, 0.75
  m/s. From the lodge's (-0.1, 1.4) a robot just set off was braked at 0.76 and
  turned at 0.74: 4 of 5 so braked fell, none of 7 handed over straight. Begun
  from 1.0 m/s (`gaits.TURN_BRAKE_X`) 4 falls of 24 there are 1. From 60 more
  starts there 10 fell before, 8 since, each in the turn it took still gaining
  speed, told 1.0 to 1.1 m/s with a bend 0.7 m ahead: not solved.
- Not kept: no speed gained in a turn. The peak stayed at 1.4 to 1.5 m/s,
  a step's own (scenarios.md); 5 of those 60 fell.
- Not kept: a sightline held with less room than it is taken with. The aim
  hopped 50 times for 107 but stayed on far ones: 59 turns in place in the walk
  for 41, and each errand 0.8 s (+- 0.4) longer.
- Not kept: a turn's gait held a stride past the last turn asked. 8 gaits under
  0.1 s, but it goes 0.6 of a walk's pace: later at the stage in 25 of the 30
  that differ.
- Not kept: a walk's gait held against a turn till that is owed 0.05 rad. For
  every turn one of 48 fell, 15 turns in place at speed; for its first step
  alone 23 gaits under 0.1 s, but off its way: from the 48 starts beside the
  bed 1.5 s (+- 0.3) later, once with its toes on the bed's frame.
