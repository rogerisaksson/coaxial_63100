# Findings: the dual-domain kernel

The kernel's steps on the robot's loop and the tests in the lodge
([protocol](../todo/protocol.md), host/lisp/humanoid/kernel/).

## The momentum observer

`machine.senses.observer`, blind, in C (wbc_gmo.c on the robot's chain, wbc.h):
the drives' torques (`edge.TAU`), encoders, IMU and estimate over M(q),
low-passed at the text's 35 Hz, split over the registry's patches by 4 least
squares, each pulling normal pinned for the next. Against the robot's skin
(`tools/sim/observed.py`, each law pass from 1 s; rms N, the robot's weight 306
N; ghost: the most read where the skin feels under 5 N):

| scene | soles | seat | hips | back | palms |
| --- | --- | --- | --- | --- | --- |
| walk | 21.4 | 4.8, ghost 41 | 1.3, 6 | 1.2, 11 | 5.9, 33 |
| chair, sit and rise | 15.1 | 30.5, 97 | 2.9, 23 | 7.8, 93 | 11.6, 174 |
| bed, lie | 15.8 | 14.7, 112 | 7.5, 36 | 19.2, 14 | 11.8, 24 |
| bed, rise | 13.7 | 12.7, 112 | 6.4, 36 | 15.9, 21 | 9.6, 24 |
| floor mattress | 6.5 | 1.4 | 1.8 | 1.2 | 6.6 |

The observer's python (an active-set QP over MuJoCo's Jacobians) against the
C, the same passes walking: 0.1-0.4 N rms a manifold, 9 at most.

The somatic manifolds (rms N, against the robot's skin; the most the skin felt):
the forefoot - the toes and of each sole the share the sole's centre of pressure
has gone from middle to ball - walking 33.9 (439), seated 81.9 (253); the
thighs' backs seated 72.0 (416), lying a 303 N ghost (the calves and heels on
the bed, no point of the robot's own). The robot's toes a patch of their own
split the sole's sum badly (walking 61.4 N rms where 20.8).

- The robot's law's M, h against MuJoCo's own constraint force at the world's
  qacc: 0.14 N at most. Given the exact contact force the split reads
  0.2 N mean on the soles, at most 1.3 N elsewhere.
- The robot's drives' friction (MuJoCo's frictionloss, 1.2-2.2 N m a drive) is
  0.42 of the loss at 3-10 mrad/s, 0.85 at 30-100, 0.97 past: a hip roll's 2 N m
  reads 20 N under a sole. Unmodelled the soles read 19.5 N light and the seat
  44 N borne walking; as Coulomb, tanh(v / 30 mrad/s), 3.3 and 27. Taken as
  bounded unknowns instead: worse (28.2 light).
- The robot's pelvis speed differenced over a law pass made the patches only the
  base rows see - the seat, the sacrum, a palm pushed along a straight arm - the
  speed's slack: walking the palms read 707 N. The IMU's specific force for the
  pelvis's acceleration: 88.
- The robot's edge reports the step just ended; summed after the law pass the
  drives' torques lagged the velocity's interval by one 1 ms step: the seat's
  ghost 52 N, aligned 19.
- The two hips' pushes lie on one line: least norm by the QP's tie-break.
- A thigh's back bears the seat (91 N on the pelvis, 89 on the thighs seated):
  counted to the seat's patch along the pelvis's up, to the back's along the
  pelvis's forward - the registry's boxes reach 110 mm ahead of the buttocks and
  420 mm below the sacrum. Without the count the chair's soles erred 43.6 N rms,
  the palms 72.

## The robot's pass: cost and null space

- On this host, a law pass's C: the robot's pose, M, bias and two Jacobians 6.2
  us, the whole-body step 20.0, the observer 31.6 (43.4 with the call) - 58 us
  of the text's 350. The observer in numpy: 599 us, vectorized 385.
- The robot's trunk turn asked 0.3 rad about up, the chest at 23.9-30.1 rad/s^2:
  the trunk's tilt kept on the primary balance pass (`within.stage1_turn1`) and
  the yaw residual solved in the 3D centre-of-mass force null space
  (`within.within_com`, wbc_shrunk.c) with standing-leg null-space damping at
  the text's 1e-4, the soles and centre of mass move under 5.5e-7 walking and
  7.6e-10 standing of the chest's acceleration (0.13 and 0.18 walking before,
  where sole bounds traded against `wrench.W_COM`); standing, the 19 N floor yaw
  couple is kept.

## Weights by force

- Taken as the observer's alone (each manifold's normal force of the robot's
  weight, slewed 4.5 up and 45 down a second), the chair's, the bed's and the
  bed's rise fell (10.2, 8.4 s): rising, the robot's law kept the seat's share
  till the seat unloaded, and the seat unloads only once the law moves the robot
  onto the soles. The text pans the rises by told keyframes and binds the force
  only in the blind settle.
- Told weights where the robot's comparator (0.18 / 0.06 of the weight, 45 ms
  dwell, 18 ms blanking) feels the manifold, gated at 4.5 up and 45 down, the
  rest the soles' (`observer.weighed`): chair, bed and bed rise met as before;
  the walk 0.70 m/s, 408 J/m, 2.50 to the bit. Rising from the chair the seat
  lets the robot go at 8.55 s where the told pan runs to 9.0: the pelvis's jerk
  peak 957 (3 492 before), the 99th percentile 409 (266). Gated by the force's
  share of the engage share instead: 416, the head 909.

## The robot's capture point's barrier

`machine.law.barrier`: the floor ask of the robot's centre of mass projected
onto each edge's h' + 14 h >= 0 (h the capture point's distance in, less 18 mm)
over the hull of the bearing soles and the observer's pressing points on felt
manifolds; past an edge, no further out.

- The chair pulled 1 m back over 0.3 s from under the robot's sit (`chair`, sit
  at 1 s, the seat touched at ~2.05): at 1.5 or 1.8 s the robot sinks into a
  squat, the pelvis at 0.56 m, the seat taken 0 throughout. At 2.0 s the seat is
  taken 0.08 for 0.05 s; the sit's rows straighten the trunk (the pelvis +41 to
  -8 deg) and the robot falls back at 3.64 s, with the barrier at 3.87 - the
  capture point held at the heel's edge less the margin for 0.5 s while the
  trunk's turn took the soles' room.
- On in every stance not striding, the barrier threw the chair's rise forward
  off the seat (pulled back from outside; the ask's stance one sole as both
  soles bore the robot). On as far as the robot's rows lean on what the
  comparator does not feel: chair, bed and bed rise as before (the chair's
  pelvis 283, head 744 m/s^3 against 266, 783), the walk to the bit.

## The robot's DC link

`machine.body.dclink`, each world step: the electrical power of the robot's
drives (work, braking negative, copper, each board's housekeeping) from the two
15S2P packs (48 V, 75 mOhm, their BMS's charge 19.6 A, estimated) into the 21
boards' DC link (33 x 10 uF X7S each, 6.93 mF nominal), implicit in the link's
volts.

| scene | peak V | least V | bled J |
| --- | --- | --- | --- |
| walk | 48.23 | 45.75 | 0 |
| chair, sit and rise | 48.54 | 45.30 | 0 |
| bed rise | 48.00 | 46.79 | 0 |
| sprint | 48.49 | 43.99 | 0 |
| hop down | 58.93 | 38.63 | 10.5 |

- A hop down's landing pushed the link to 60.78 V with the text's sinks alone
  (spine, shoulders, elbows: 880 W of d-axis copper); every board bleeding the
  current the drive's peak leaves the torque: 58.93.
- The bleed's copper is not yet in the robot's drives' heat.
- A drive drew its power over its board's volts, whatever those were. As the
  robot fell at a stop its drives asked 6.8 kW of the packs: 27 V, 19, -367,
  then none a number, and the robot's loop ended on a singular matrix three law
  passes later, 1 of 100 stops after a run. An inverter draws no more than
  sqrt(3)/2 of its phase current from its link, nor of the current its volts
  hold against the back-EMF: so bounded the volts sag and stand, and a walk, a
  run and a leap go to the same bit as before. What braking gives is as it was.

## The blind field

`machine.senses.field`: while a seat's contact rows wait on a seat that does not
bear the robot and the rows' height has landed, the robot's height seeks down at
the text's 0.30 m/s through 43 ms; held while the rows lean on a manifold, the
field's floor the knee where the thigh meets the shank less the text's 0.28 rad.

- The chair dropped 4 cm after being seen: the robot seeks, finds the chair and
  sits (pelvis 0.52 m, the seat 0.85); without the field the robot hovers 4 cm
  over the seat. Rising from the chair the robot falls (11.7 s): the rise's rows
  are laid for the seen height.
- The chair pulled before bearing the robot (1.5 s): the robot seeks to a squat,
  pelvis 0.50 m, the seat taken 0. The field's seek back (0.12 m/s) dropped:
  sought, the capture point went 0.18 m behind the soles' middle and the robot
  fell; with the barrier on as the field sought, the chair's rise fell (9.88 s);
  seeking while the rows still descended pressed the seat, the pelvis's jerk 283
  -> 490.
- Crouched at 0.47 m the observer reads 61-99 N on the seat the robot's skin
  does not feel; a rise said there takes the latched ghost 0.15.

## The body schema

`machine.law.schema`: the text's 18 capsules by the text's names, frames and 13
pairs on the robot's skin (`figure.BODY`; the sole a capsule as wide as the sole
from heel to ball, the knee at the text's place). The text's own are another
body's: a shank 0.41 m and 68 mm round where the robot's 0.38 and 50, thighs 95
mm round, through each other at the robot's hips 95 mm off the middle. The ask
of the robot's posture held to each near pair's ECBF (11 Hz, 1.05), least in the
mass metric on the evading joint of the pair's barrier, within the drive's peak;
each pair's floor raised by the braking distance through `machine.body.bemf`.

- Walking (`play_walk`, 4 334 law passes, the pose of the robot's law): the feet
  22.8 mm apart at least (floor 7.5), shanks 41.9 (12), knees 40.8 (12), forearm
  and hips 30.3 (15), hand and thigh 66.3.
- The text's log-sum-exp at 25 /m lies up to log(13) / 25 = 103 mm under the
  least: walking the sum read -43 mm with every pair clear.
- The model in the robot's law is posed elsewhere within a pass after being
  sensed (0.167 rad off at 8.008 s walking): read there, the pairs' rates came
  out at metres a second. The shield poses data apart.
- The shield's change on all 21 of the robot's joints, unbounded: the wall's
  wobble fell at 6.94 s (the forearm closing on the hips at metres a second),
  the 5 ms jump barely left the floor; on the text's evading DOFs with the
  text's limb synergies (waist, spine, both shoulders) within their peaks: the
  turning replay at +0.2 mm fell at 10.90 s, the left forearm held 228 passes
  closing on the hips 49 -> 21 mm, the posture moved up to 1.1 rad; on each pair
  barrier's own DOF on the barrier's side, the forearm's abduction taken as the
  shoulder's flexion: the replay stood (87 passes held), the forearms of the
  charged jump held at 32-88 mm off the hips, the shoulder's target moved 3.15
  rad, and the robot fell at 2.43 s. The robot's shoulder only flexes: that
  pair's demand spilled whole, all three stand, as the base.
- The robot's smoke walk (`ortho.py --walk`) the base's to the digit: 2.50 off a
  woman's walk, landing load 1.39.
- A pass idle: 170 us in Python (22 Jacobians 67, the nearest points 52, the
  braking reach 35).

## The room on the robot's shield

The robot's things (the map's boxes, read at the text's 120 Hz) against the
arms' capsules through the elbows alone (the text's limb synergy the robot has),
each box's patches by the text's affordance kernels, open by the approach window
where scheduled or felt: tried and undone. At the doorway's jambs (test_errands'
measure, deterministic) the robot's arm struck at 95.5 N with the shield and
94.0 without on the left, 240 and 208 on the right; the shoulder yielded -0.31
rad with the shield where -0.53 without on the left (the test's -0.40), -0.75
where -0.56 on the right: the elbow spared no strike and halved a yield. The
room's boxes stay the robot's gauge's (`machine.way.wayfinder`); the text's
shield holds the trunk by the balance bus and the legs by the footholds, neither
the robot's yet.

- The robot's legs held off the room through the hips (the self-collision
  barriers' DOFs): walking into the wall at +0.2 mm the knee was held 466 passes
  31 mm into the wall and the robot fell at 7.13 s where the base meets the
  wall. The arms alone, the robot meets the wall.
- A synergy's trunk joint moved for an arm (the yaw of the robot's waist): the
  Sit To Stand take's replay (falling on the base at 7.12 s) fell at 9.23; the
  robot's own side's, 6.19; the arms alone, 5.83 - the forearms held 6 mm off
  the chair's back behind the robot 19 passes.
- The shield's cost a law pass on the lodge: 2.2 ms with bounding spheres (a 3 m
  wall's reaches every capsule: 73 pairs) and 40 golden steps on none; 0.54 ms
  with the box's distance to the capsule's middle (0 pairs walking the lodge),
  21 steps (a thousandth of the skin), the boxes laid once a refresh, the
  kernels as a matrix. test_errands ran past the 300 s wall on the first.
- A capsule's axis against a box by golden section: 24 random pairs within
  2.1e-5 m of a 20 001-point walk, the bracket's share of the segment.

## The robot's map

`machine.eyes.registry`: the text's 256 slots of what the robot's looks told the
robot - the eyes' or their stand-in (the world's boxes), those the eyes' frustum
shows at the box's point nearest the eye -, matched to a slot of the same kind
in the Wasserstein metric over the slot's and the look's variances (chi2 5.99),
the text's log-odds (+0.85 a match, -0.22 a miss before the robot's eyes, 0 in a
blind spot 45 s, pruned under -3.5, the robot's buses' at 1.8); a slot's drift
the still model's summed innovation, past 16.27 a mover at the slot's velocity.

- The robot's bed errand through the lodge (29 s): 45 of the lodge's 53 boxes in
  the map, each once, none moving; the lamp, the roof's slabs, the switch, two
  rail posts and a timber the robot never looked at; 36 swollen as the eyes left
  them, 32 mm at most.
- Every prop a look each refresh: all 53 in 25 ms, nothing behind the robot a
  blind spot. The robot's eyes' frustum on the looks.
- Associated over a thing's own size (the Wasserstein gate on the half sizes): a
  pane's gate reached a neighbour 1.1 m off, the slot jumped, read as moving,
  and the velocity carried the slot away - 9 movers, the door 9 slots, 50 for 53
  props. Over the position's precision and within the kind: none.
- The chair shoved at 1 m/s under 8 ms looks: one slot, the still model's drift
  past 16.27 at the 28th look (0.22 s), the slot's velocity 1.00 m/s.
- The door ajar at 0.8 passed 3 of 3 on the robot's map's boxes.

## The wayfinder

`machine.way.wayfinder`: the robot's trunk twisted through the gap the way meets
0.6 s on among what the high band meets; the wayfinder's backward coupling (the
robot's flow bent by the rows a shield holds against the room, Sherman-Morrison
at eta 18.5) waits on such rows.

- The robot's chest 364 mm across the upper arms' skin, 194 deep: a gap at 0.8
  of the width takes 73 deg of twist; 0.99, 57 (past twice atan(depth /
  across)); under 0.3, the text's most (75).
- Test 1's door (`tools/sim/doorway.py`): the lodge's door locked ajar at 46.2
  deg, 291 mm (0.8 of the robot's shoulders) between the door's edge and the far
  post, the robot's exit said from 1.3 m inside: through at 3.0 s, no bump, the
  waist twisted 28 deg 0.15 m past the door's line and 51 deg at 0.29 m, the
  arms 55 mm clear of the door at the line.

## The robot's drives' back-EMF bounds

`machine.body.bemf`, the text's quadrant law on the robot's link volts, the
boards' own. On 48 V motoring falls under the clamps of the robot's law past 9.2
rad/s (hip roll), 14.7 (hip, knee), 16.8 (ankle), 24-26 (shoulder, elbow, neck);
braking keeps the peak. The robot's walk never reaches the bound. The robot's
law each pass (`machine.stack.shrunk`, wbc_step.c, wbc_shrunk.c): the ask shrunk
as one to the clamps as before, each drive clipped to these bounds.

- Bounded at each drive's nominal peak, the robot's war emergency power was
  taken (63 N m at 3.02 s walking): the walk 2.50 -> 2.54 off a woman's. The
  peak is the law's own limit.
- The robot's ask shrunk as one into these bounds: a fast joint's motoring bound
  took the whole ask down and felled the landing of the charged run leap (6.64
  s), where the base and the clip stand; the step has no box a drive to trade
  in.

## The discrete phase margin

`machine.law.margin`, `tools/sim/margin.py`: the text's lock-in at 15, 22, 30
and 38 Hz on the robot's loop broken at a drive's torque, standing, 0.5 N m. The
four at once beat 7-8 Hz apart through the lock-in's 250 ms leak, 9 % of each in
the others': each frequency in turn, 1.5 s. A known loop (a PD on an inertia,
the torque 3 ms late) read within 0.11 dB and 1.7 deg.

| loop | 15 Hz | 22 Hz | 30 Hz | 38 Hz |
| --- | --- | --- | --- | --- |
| ankle | -7.9 dB, 1 deg | -0.6, 164 | -5.0, -177 | -7.8, -174 |
| knee | -17.0, 149 | -22.5, 25 | -23.7, 25 | -25.2, 25 |
| hip | -21.4, 65 | -26.0, 52 | -26.0, 22 | -26.9, 14 |
| shoulder | -26.3, 92 | -30.1, 87 | -36.0, 73 | -40.5, 70 |
| spine | -15.5, 122 | -21.5, 50 | -25.5, 35 | -29.2, 27 |
| hip walking, gearboxes in | +9.2, -114 | +3.2, -101 | -4.1, -171 | -9.9, -163 |
| ankle walking, gearboxes in | -21.5, -57 | -17.5, -137 | -25.0, -178 | -14.8, -178 |
| knee walking, gearboxes in | -17.2, -44 | -9.7, -130 | -11.2, -142 | -14.3, -169 |
| shoulder walking, gearboxes in | -0.0, -111 | -5.6, -153 | -14.0, -171 | -21.1, -173 |
| spine walking, gearboxes in | -8.0, -38 | -2.7, -103 | -8.7, -144 | -8.1, -173 |

- Rigid, every loop past -3 dB keeps the margin; the phase of the robot's ankle
  turns through 180 deg between 15 and 22 Hz, the gain margin there 7.9 dB.
- The robot's gearboxes in (`physics.BOXED`): the hip's loop at 22 Hz +3.9 dB
  with 24.8 deg - the text's rollback, K_d and gamma to 0.65. At 1 N m the same
  hip +0.2 dB, 88.8 deg: the gearboxes' play, the loop's gain rising as the
  probe sinks into the play.
- With the probe off u = c and the lock-in reads L = -1, 0 dB at 180 deg at
  every frequency, whatever the robot's torque. Walking, the gait's own torque
  at 30 Hz swamped a 1 N m probe: every leg loop read 0 dB near 180 deg there,
  alike at 0.25-1 N m - that attractor, not a crossover. The tool locks in on
  the probe's own response, each pass less the same pass with the probe off (the
  robot's session deterministic); standing the tool reads as before.
- Walking so (`--walk`), gearboxes in: no loop past -3 dB under 38 deg - the
  robot's hip +9.2 dB at 15 Hz with 66 deg and +3.2 at 22 with 79, read within
  0.5 dB and 9 deg at 0.5 and 1 N m; the shoulder at crossover at 15 Hz with 69
  deg; the rest under -8 dB. The text's rollback is not live as the robot walks,
  K_d and gamma 1.00; standing with the gearboxes in, the rollback is live,
  0.65.
- The insert's D low-pass (`filter-derivative-channel`, a second-order
  Butterworth at 42 Hz) lags 45.6 deg at 22 Hz and 30.1 at 15: the walking
  margins of the robot's hip, 79 and 66 deg, go to 33 and 36, under the text's
  38, and the hip's standing 24.7 with the gearboxes in goes under 0 - the
  turning walk the low-pass felled alone (scenarios item 10). The cutoff that
  keeps 38 deg at both walking is 46 Hz; standing with the gearboxes in no
  cutoff does.
- On the loop (`margin.monitor`, laid by `sprung.laid` with the gearboxes
  in): the probe rides the 1 kHz C pass (`wbc_beat_drive`, `probe_at`), one
  board's feed and no frame more; rigid, laid by default, the probe moved the
  low chair's errand off course (test_errands) and no loop needs it. Taking
  `c_law` out cancelled `world.motor` (`u`, dead probe -6000 dB) and tore out
  333 Hz law feedback at 22 Hz (+162 deg flip). Locking in on `u` and `u - d`
  over two ~0.60 s whole-cycle Hann half-turns with bipolar reversal at the
  1 kHz stride lag (`LAG_CAP = 1500`) and play-clearing amplitude (3.24 N m
  hip/knee/spine, 4.62 ankle, 1.54 shoulder) catches a dead probe at 0 dB /
  0 deg (0.35 / 0.50), matches `tools/sim/margin.py` within 0.2 dB / 0.4 deg
  standing and across steady walk (`(1.00, 1.00)` on all five, tilt 3.01 deg
  at 31.5 s), and scales `g['wo']` with `K_d` and `gamma` (`wo = 250` boxed
  hip: +1.5 dB / -167.1 deg -> 0.35 / 0.50 -> -8.8 dB / +98.9 deg at 22 Hz,
  -10.8 dB / +64.4 deg at 30 Hz).

## The lowering

`machine.texts.lowering`: a gait folded into a bank of the text's ABI
(wbc_soa.h, 2 176 bytes on 34 lines) over the robot's nominal gait's, the
fields' offsets held by `static_assert`s; the room's schedule four banks.

- The text writes every field at `offset + 4 joint`: a node's track (0x80)
  would land on the stride (0x84) and the clearance (0x88). Each node's only
  where the robot's nominal gait says a field of several (`dc-offset-rad`).
- The thorax's 8 Hz low-pass at 1 kHz in float32: the DC gain 1.6e-5 over unity,
  the rest wandering 1.1e-6 at 0.3 over a second. Seeded on the double
  coefficients the filter drifted 4e-6 from the seed; on the float32 ones the
  loop runs, the first output the rest.
- Swapped settled at 0.3: seeded, a step of 8.6e-7; unseeded, 0.2998 - back
  within 1 % after 130 ms.
- A bank rides the robot's link table as words, bit for bit; the loop's biquad
  in C (wbc_soa.c) Python's bit for bit.

## The robot's right-invariant EKF

`machine.senses.inekf` beside the robot's estimate: SE_2+2(3), the IMU's mean
over each law pass carrying the filter, each sole's point under the insoles'
centre of pressure - foot and toes by their loads - measured last pass and
re-laid each, weighted by the observer's share of the robot on the sole, the
text's Mahalanobis gate (11.34) a slide (`tools/sim/drifted.py`; m and m/s,
estimate / EKF):

| scene | went | floor drift | height drift | speed p90 |
| --- | --- | --- | --- | --- |
| walk | 11.15 | 0.151 / 0.017 | +0.059 / 0.000 | 0.049 / 0.015 |
| turns | 3.92 | 0.025 / 0.012 | +0.042 / 0.000 | 0.023 / 0.008 |
| moves | 3.97 | 0.044 / 0.003 | +0.073 / 0.000 | 0.029 / 0.011 |
| strafes | 0.19 | 0.005 / 0.002 | +0.032 / 0.000 | 0.014 / 0.006 |

- Each bearing sole is a look at the floor the last one stood on, within the
  sole's give of 5 mm (`inekf.stood`), weighed against the height's own drift.
  On its contacts' stillness alone the EKF rose 22-45 mm over these scenes: a
  sole's point sinks in the strike, 0.85 of the weight on it by then, and is let
  go before it rises. Told the points' true travel, the drift was gone (0.8 mm);
  a give proportional to the felt load, a first-order one, and a share ramped in
  over 160 ms left -25 to +123 mm. The same for a give of 2 to 20 mm.
- A sole being let go tells its point 45-107 mm off at a share of 0.07-0.14:
  another floor is taken from the sole that bears most alone; from either, the
  floor walked 10 mm in 14 s.
- The EKF's sole points walked as the slip gate's 0.08 m/s: the EKF took the
  robot's IMU over the soles, 1.02 m off in 13.5 m. Gated on 0.24 mm a pass,
  every contact a slide: 1.41 m. The IMU read at the pass's end, not the mean:
  0.25 m/s off.
- The foot's insole alone: the robot's pelvis sank 0.39 m in 13.5 m as the soles
  rolled onto the toes.
- The robot's eyes' innovation (`visual-innovation-law`) is not in the EKF.

## Equinus reachability on the loop

`machine.law.somatic.equinus_ankle` reads `modulate-kinematic-reachability`'s
0.58 rad talocrural plantarflexion slew (`SLEW_HI`) and Achilles series-elastic
quality factor `ACHILLES_Q = 1.65` over `rho` 0.86-0.98 whenever the robot is
borne upright above `seated.POPLITEAL` (`dorsal` off), rolling standing soles
onto their balls via `ask['settle']` and plantarflexing non-hanging open-chain
ankles while leaving standing, walking, and supine bed passes unchanged to the
bit. In `chair-dismount`, `joints.bodily`, `machine.moves.sensed`, and
`wbc_sensed.c` read `forefeet` (`soles - heels`), metatarsal `balls`, and
`heels` apart from `edge.CELLS`: `:vault` holds 10.0 deg
plantarflexion until `:forefeet` catches (`fore >= 0.78`, `ball >= 0.12`,
`heels == 0 N`) before `:lean` lowers the robot's heels onto the floor.
