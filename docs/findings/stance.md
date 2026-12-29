# Findings: how the robot stands and reads from the side

The coax build stands still with a hollow back: its trunk leant 6 degrees
back on a level pelvis, its knees the walk's 6 degrees, its hips 49 mm ahead
of its ankles, its arms plumb. Walking, crouched, sat, lain and going over
the floor the back is straight. What the eye reads as form is the guards' on
a rise under them, and the chest's drives stand 25 mm further back than they
did.

## A back leant back costs the walk

The trunk leant back on a level pelvis, the legs leant ahead to keep the mass
where a straight back has it. Walking 10 s, the double supports from 3 s on,
and of the 13 windows a tuner's table may be laid in (`tap.due`) those with a
pass that has both soles locked (`patch.locked`):

| The back's lean, deg | Double support, ms | Windows with a locked pass |
| --- | --- | --- |
| 0 | 39.4 | 6 |
| 2 | 36.0 | 6 |
| 3 | 34.7 | 2 |
| 4 | 32.6 | 0 |
| 5 | 29.4 | 0 |
| 6 | 27.9 | 0 |
| 8 | 23.2 | 0 |

- At 8 degrees no table was laid while the robot walked, and seven suites
  went red. At 2 the walk held, but three hops in a row landed 25 degrees
  over.
- The legs' lean is innocent: legs leant 1.5 degrees under a straight back
  gave 40.5 ms; a back leant 8 over plumb legs 29.3 ms, from 12 to 66.
- So the hollow is a standing posture's alone (`machine.law.hollow`): whole
  while the robot stands still, gone as it walks, folds its legs, leans, or
  is borne by a seat or a bed.

## The hollow goes, and the frame with it

The law's frame is laid once, of the robot as it is set down
(`statics.frame`): its pitch, its knees' rest, its legs' reach, its arms'
hang. With the posture and the pitch gone alone, the knees' bend - laid off
the frame's knee, a stance's 2 degrees then, and added to a posture's knee
gone to the walk's 6 - folded 4 degrees too deep. The whole frame goes now
(`hollow.FRAMED`):

| Asked | The pitch alone | The whole frame |
| --- | --- | --- |
| A crouch 0.60 of the height's unit | 0.677 | 0.594 |
| A walk 0.25 low, over 6 strides | 0.340 | 0.28 |
| The walk's leap, landed and walked on | fell at 5.05 s | stood |
| A chair lost behind, sought and sat on | fell at 6.4 s | sat |

- The frame the hollow goes to is the one the world lays of the robot set
  down with a straight back, within 1e-6 (`test_postures`).
- The manifest's knee is a straight back's too: the texts fold the seats and
  the beds from it. Told a stance's 2 degrees, a seat's text and the law
  stood 4 apart.
- The hollow goes with the mass's speed over the floor too, 0.15 to 0.40
  m/s, however the robot came by it, and comes back over 1 s
  (`hollow.sped`). A hand pulled back 25 N for 1.1 s set the robot stepping
  back 1.17 m and going still, leant back at every step; main stood after
  0.70 m, the stance now after 0.81. Back as fast as it went, from 0.10 m/s
  on, the hollow came and went with a stand's own sway after a stop.
- The study, the build on drives as bought, keeps the stance it had: its
  pelvis tipped 6 degrees and nothing of the coax's. Both as one stood its
  spine 12 degrees back.

## Stood, against a human

A human stands with the line of gravity 47 to 58 mm ahead of the ankle,
through the hip within 5 mm and ahead of the knee, which it locks (Di Giulio
and Baltzopoulos 2019, 13 adults on a force plate).

- The robot's law holds the mass over the soles' middle, 31 mm ahead of the
  ankle, whatever lean the stance tells the legs. Set down with legs leant
  2.5 degrees or 3.55, the robot stood the same half a second later: knee
  5.4, ankle -6.7, pelvis 52 mm ahead of the ankles.
- The knee stood at 5.4 degrees for 2 told, at 5.6 for 4. The height's spring
  asks the mass up 0.146 m/s^2 for good and nothing gives: 4.8 N of the
  weight's 323 that the stack does not deliver, and no integral. The legs
  stand 0.72 mm short, which near a straight knee is 3.4 degrees.
- That holds on every build and is not put right here: every height in every
  scenario would move. So the stance is told as the robot stands it
  (`[figure.stand]`): its knees the walk's 6 degrees, and its legs' lean not
  told but found (`tipped.legs_lean`), the one that lays its mass over its
  soles' middle: 3.65 degrees, its hips 49 mm ahead of its ankles. Set down
  so the robot stands where it was set: knee 6.0, ankle -6.8, its pelvis
  48.7 mm ahead.
- A straighter standing knee waits on the step's solver: at a knee of 2
  degrees `wrench.step` and `wbc.step` stand 1.44 N m and 4.9 N apart, and
  from 4 they agree.

## A floor is told from the ankles

- A floor is told the robot from where it stands (`worker.told_floor`), and
  was laid from its pelvis's estimate. The hollow holds the pelvis 49 mm
  ahead of the ankles, so every riser of the stairs lay 49 mm further on
  than it stood.
- Read a pass at a time, the mass, its speed and its capture point were
  main's to 1 mm through the walk's start. The landings were not: the left
  sole's was laid 15 to 22 mm short, the right's at 0.173 to 0.180 m for
  main's 0.131, flat before the first riser, and its toe met the riser.
- The floor is laid from the ankles now (`hollow.ahead`): the stairs are
  risen from 7 of 7 lays, turned -0.0003 to 0.0003 rad, where main rises
  from 5. Which lay falls is chance, on main too.
- No rate of the hollow's going moved the first step: gone by a rhythm's
  gain of 0.1, 0.2 or 1.0, or lagged 0.5 and 1.0 s, the left sole first
  landed at 0.034 to 0.036 m for main's 0.051.

## The arms hang plumb, in the hips

- Hung plumb under shoulders leant back, an elbow's mount and a forearm's
  guard stood in the hip's drives: 1079 triangle pairs of an arm and a hip
  crossed a side (`clips.crossed`) - the elbow's outlet, a black pipe 34 mm
  long, 6.9 mm deep in the rim of the hip drive's board 588, the forearm's
  guard in the hip's yaw part 491. Drawn, not borne: the model's arm and hip
  do not meet.
- The guard's share was the guard's own fault. A guard is laid clear of the
  mechanism by its limb, and at rest the hip's drives hang by the forearm: the
  guard was laid round the outside of them, 87 mm behind a tube 16 mm round,
  its cells drawn long. A guard clears its own limb's mechanism alone now
  (`machine.body.guards.clears`): 22 mm behind, and nine guards cross nothing
  off their limbs (`stood.worn`). Turned out by 14 degrees instead, it tore
  to four cells.
- The outlet's share stands. The hip drive's cover is as wide as its motor's
  clamp, so the 70 mm board in it gains 1 mm, and the pipe meets the rim again
  as the arm swings ahead however it is turned.
- No hang of the arm clears it for nothing. Swung back 8 degrees none
  cross, by 2.7 mm: a hand pulled back and let go then ended 0.11 rad
  short of its rest, behind the hips, and the chair's sit and rise rang a
  wear alarm on an elbow. Swung ahead the arm crosses more, 1691 pairs at
  4 degrees, and clears at 20. Hung 3 degrees out as it stands it clears by
  2.6 mm at every swing, and the robot sat down on the chair from 67 of 72
  starts, plumb from 72: three fell braking out of a turn on the way. The bed
  (36 of 36), the 108 exits and the loft's stair were as plumb.
- So the arms hang plumb, as every errand was laid for, and the crossing
  stands: a hip narrower under the elbow would end it, or the elbow's drive
  15 mm further out along its own axis.
- An arm drawn in beside a post reaches as far forward on the trunk whatever
  the posture holds the shoulder at (`beside._in`). Told off the stance's
  rest for good, the walk reached 6 degrees further through every door.

## The chest

- Each chest drive's stack stands 25 mm back on its own axis, and its board,
  the library's 70 mm one for 50 A, sits on the motor's back. The joint's
  peak is its gearbox's, 30.7 N m at 36.8 A, so the smaller board holds it.
- The trunk weighs 10.74 kg for 11.06 so, its centre 5.3 mm further back.
  The bed's exit move, laid for the old trunk, rolled the robot off the bed
  in 4 of 9 rises; its hands stand 22 degrees out for 20 now
  ([wriggle](wriggle.md), the way out).
- The mount's legs lean 40 mm: the margin is x1.12 at 412 g with nothing
  hung over (x1.35 with the boards apart on the breastbone). Leant 47 mm,
  1.1 cm^2 hung over; leant 34, x1.10.
- The shoulder's check stands: held x1.171, 1.5 mm of air, travel -30 to 95,
  least lever 0.402. Bowed and rolled, the trunk clears the hips' drives by
  12.4 mm.
- The collar is not drawn on the built robot. A guard lies across the chest
  in its place.

The tee's depth, mm, at three shares of the height down from the crown:

| | 0.25 | 0.30 | 0.35 |
| --- | --- | --- | --- |
| The pictures | 251 | 232 | 237 |
| The stock's chest | 265 | 258 | 259 |
| Drives back, boards apart, no guard above | 256 | 243 | 227 |
| Boards on their motors, a guard above | 280 | 278 | 264 |
| As built: each guard one even plate | 267 | 266 | 255 |

- The tee lies on the hull of what the trunk carries. The guard above costs
  nothing of it: taken out, the measure reads the same to the millimetre,
  for the shoulders' stages stand as far ahead as the guard's face, 0.126 m.
- What was over at 0.25 was behind, and air: the back's guard stood 140 mm
  behind the trunk's axis where the boards under it end at 79. No board had
  to move: laid by what it covers the guard stands at 103, the bare trunk
  230 mm deep for 274.
- What is left is the tee's own fall: from the shoulder blades to the seat,
  23 mm off the trunk behind and 10 ahead at 0.25.

## The guards

- On a bench with no likeness beside the tree the built robot drew no guard
  at all. They are laid on the figure's own shell there (`plated.own`), and
  on a rise under the bust and round the hips (`coaxial.graphics.formed`).
- The hips measure 375 to 380 mm across under the jeans (the pictures 382).
- A thigh's pad ends 10 degrees behind the leg's side: a leg's back wears
  none. The robot's falls off its bed were laid at the pad's door, on one
  start's word; with the stock's pad the robot rose no oftener (5 of 9), and
  with the stock's whole body under these guards 9 of 9.
- A strut ran from its guard's back to the nearest tube through every drive
  between: 12 025 triangle pairs of guards and mechanism crossed. Each ends
  on the first part it meets now (`tools/render/stood.py`), as the sketches
  stand theirs; none crosses.
- A guard clears the mechanism by its faces, not its corners, and the
  trunk's as far out as its chest's drives stand. Within a limb's reach of
  the axis the bust's cups never saw the drives under them: 448 pairs a side
  crossed. Counted 98 mm aside of the middle they still cut the drives' outer
  corners, at 108: 47 a side. Counted to 112, none of the nine guards crosses
  anything (`stood.worn`).
- A guard's surface was read from its shell's corners, in rows of 15 mm and
  sectors of 15 degrees, a sector with none taking its neighbours' round the
  row. In rows where the shell has no corner behind, the back took the bust's
  reach ahead, 147 mm for its own 43. The shell is told over its faces now
  (`shapes.faced`), as the mechanism was.
- Read finer, the table laid the cups in lumps over the rods' ends; its hull
  fell in at the rim where the mechanism ends. A guard is a thin plate laid
  over what it covers now (`thin_plate`): of all sheets nowhere under it the
  one that bends the least, solved exactly. Each rests on a few points and runs
  evenly between. A part beside its rim it passes by: over the shoulders'
  horns the chest's guard had bent up into wings.
- The tee's sleeves are 400 mm round and 190 long, over the arm's guards:
  the cloth stretched 17.6 % in the moves before, 5.9 after.

## The weld

- The built robot's mechanism was joined in cells of 6.8 mm
  (`mecha_coax._GRID_M`). That tore what the sketches draw: a honeycomb's
  struts to shards, a hose's rings ragged, a tube's round to patches.
- Joined in cells of 1 mm it draws as the sketches do. In 3 mm it tore
  still, in 2 a seam showed here and there. The robot is 860 000 triangles
  for 204 000, and the page draws 60 frames in the time it did.

## A round seat

- The seat's net stays the dome it was, 35 mm behind its drive, and is worn
  under the jeans. Laid tight over the drive, 15 mm behind it, or left off a
  dressed robot, the jeans hung straight down from the tee's hem and the seat
  read as flat.
- The net is drawn alone: the robot's model and its law are as they were.

## A T-pose

- `joints.PROGRAMS['t_pose']`, said with the legs and the trunk kept
  (`{'joints': 't_pose', 'keep': 'legs trunk'}`): each shoulder rolled out,
  held 30 s, then hung as the robot stands. The law balances the robot under
  the arms the program drives.
- Asked 80 degrees the shoulders hold at 78.4. The elbow stands 27 mm under
  its shoulder and the hand level with it, 0.527 m out: the forearm's
  carrying angle lies between them. Asked 84 the elbow is level and the hand
  52 mm over.
- Stood through it the pelvis sinks 1 mm and moves 7 mm ahead.
