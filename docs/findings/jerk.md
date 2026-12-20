# Findings: jerk

Each segment's peak jerk through the robot's transitions (`tools/sim/jerk.py`,
the referee's 20 ms windows; the scenes in [scenarios](scenarios.md)) against
the steady walk's - pelvis 805, torso 815, head 870, hands 7703-7871, feet
5303-5430 m/s^3: strafes 1.1, a spin 1.9, the chair 2.8, turns 3.5, a sprint
3.6, moves 3.8, a hop down 3.9 (no hop: the robot stands on the seat), the
weave 4.0, a start and stop 4.2, back 4.4, the head the worst in most.

- The steady walk's hands at 7700-7900 m/s^3 are its double support's: the
  pre-swing fold's row, asked whole as the other sole lands, has the step pull
  the standing sole up to 278 N off the floor; the soles planned 87-191 N of
  the robot's 287 N, the pelvis -9.3 m/s^2, the shoulders 30-36 N m. Bisected:
  the sensed toe-off (fb3fc31da) 1789 -> 4138, the leaf's torque loop
  (41c734a1b) to 7300. The fold's row weighed by the other sole's felt share:
  the hands 7978 -> 5252, the head 1007 -> 1098, a turn's hand 1.29 times, the
  knee's row still pulling: not kept.

- A start's spikes sit on the first landings, the trailing sole leaving 9 ms
  after the other lands: the toe's 13-65 N stood and let go the sole each law
  pass, the robot's asked acceleration 1.2 m/s^2 across and back every 3 ms. The
  robot's asked jerk is no higher there than walking (p99 343 against 439
  m/s^3); the weave's is 4 times (1767).
- At the window's switch, a start's and a steady step's are alike: 21 ms after
  the other landed, the sole bearing about half the robot's load. Out of the
  support region in one pass, the robot's weight swung between the soles every
  10 ms and the head went 22 m/s^2 across.
- The trailing sole's share let go over the double support of the robot's
  rhythm: starts 4.0 -> 2.5, the walk 412 -> 448 J/m, 2.61 -> 2.78 off a
  woman's. A released sole kept down until the swing: `play_about` 11 of 13
  wobbles, walking shoves 28, but at the tree the robot stepped in place for
  good - need 1 each step, no double support to settle in: the robot's stop
  rests on the released sole standing again.
- Under the let-go, the robot's step: in double support the striding projection
  planned the weight's split flipping a pass - [0, 379], [382, 0], [0, 384] N -
  and at times [0, 0]. The robot's soles on their ball and heel, each one's room
  a line, the projection met the split through the soles pushed against each
  other - 926 N along one, -906 along the other: in the kinetic energy's metric
  1e-7 per N^2 against 0.03 for a push that moves the robot -, drove one to pull
  and let both go: 11 times in 12 s of the walk, 7 in a start and stop.
- Each standing sole's wrench kept in that metric, W_KEEP 3 of the sole's share
  of the robot's weight: none let go walking; the walk's peaks 553, 590, 597,
  1398-1840 m/s^3 (pelvis, torso, head, hands); a start 1.6 of them, turns 6.5,
  a spin 5.9, the weave 13, the chair 13.4, a hop down 18.7; the walk 408 J/m,
  2.55 off a woman's (412, 2.61); the bench 62 of 87, 80 N walking 29 (28), 200
  N standing 15 met (14), walking 17 (21). At 10 the tree and the hole fell at
  two wobbles; at 30 2.84 off; at 100 let go 187 times.
- A seat the robot rose from: a contact let go in a pass, the contact's point
  still held, asked 5134 N of a sole; let go when the step would have the
  contact pull, 488 N at most - the bed 7 -> 9 of 13 wobbles.
- Not kept: a support's push weighed by the support's distance from the robot's
  ZMP - no seat used till the robot is over the seat, the chair fell at 4.7 s;
  the blend eased, the rate and acceleration nothing at the ends - a spin 4.6 ->
  1.7, turns 2.8 -> 8.5, the head 35.4 mm aside (35); a swing asked as far as
  the sole no longer bears - 401 J/m, 2.64 off, the weave as before; a standing
  leg's servos softened by the leg's load - every digit the same.
- Left: a sole let go at 60 N on the toes, the other then 715 N where the step
  planned 192 (turns, the weave); a seat's touch flickering as the robot rises;
  a hop's landing.
- The let-go proper: held still standing, the trailing sole is asked about 35
  m/s^2 the first pass swinging - the toes' need (half a sole and the toes by
  the tilt) whole at once, the clearance's cubic rise -, the sole's hip 8 ->
  -158 N m, the other hip -1 -> 115, the robot's centre of mass -3.0 -> +2.3
  m/s^2 up. Not kept: the rise quintic and the toes' need eased in with the
  rise - 780 m/s^2 the third pass, 600 J/m; the toes' need eased into place
  alone - 100 m/s^2 the second pass, 2.92 off.
- In the weave a sole let go bearing 63 N jumped the feed of the robot's upper
  body 133 N m in the pass, the swing's first ask 89 m/s^2 - the steady walk's
  let-go 56 N, 13 N m, 35 m/s^2. Before the let-go the right sole, in the stance
  phase on the toes and read by the corners 24-37 mm over the floor, bore 30-39
  N and nothing a pass about and stood and was let go each. The sole's lowest
  point read with the toes' tip: let-gos 35 -> 60, the robot's walk 2.52 -> 2.60
  off: not kept.
- A sole's push capped in the robot's step over the sole's pre-swing, nothing
  left as the swing begins: the step planned 0 N on the sole the pass before
  every let-go of the walk and of the weave - and planned about that already -,
  and the sole bore 47-58 N as let go, the upper body's jump the same (12-16 N m
  walking, 130 N m in the weave). The leg holds the sole to the floor through
  the drives' tracking and their observer, not the step's push: not kept.
- The swing along and across on the least-jerk path from the sole's
  acceleration, none if the sole stood: the let-go's upper-body jump 12.6 -> 7.2
  N m walking and 133 -> 59 in the weave, the swing's first ask 35 -> 25 m/s^2;
  but the robot's walk 2.52 -> 3.52 off, the knee landing at 42 deg - the old
  spring was the limb's own stiffness through the whole swing, and the path's
  horizon, held to the spring, lagged. The old spring's ask changing no faster
  than 4 000 m/s^3 (the feet of the robot's steady walk): the jump 7.8 N m
  walking and 113 in the weave, the walk 2.56 off, every segment's jerk peak and
  the hips at their clamps 3.3 % of passes as before: not kept.
- The weave's worst, a hand's 18 181 m/s^3 at 4.49 s: the trailing sole let go
  as the swing goes 3.3 times the rhythm (`stride.hurried`), the clearance 0 to
  12 cm in 24 ms - 328 m/s^2 up asked, 170 along; drives at up to 16.8 times
  their clamps, clipped after the solve, the other sole 764 N where 166 planned.
  The chair's rise (a hand's 20 161): the standing rounds' split flipping a
  pass, [343, 1], [56, 211], [532, 0] N, drives to 385 times, as the seat's
  contacts come and go under the robot - [68, 69], [0, 96], [0, 0], [53], [63,
  3] N planned on them 3 ms apart. A hop's drop 11.5 times; the spin 2.5; turns'
  worst under the clamps (0.1).
- Not kept: the drives' limits in the step - a torque past the limit pinned as a
  row in the standing rounds and a face in the striding projection: the weave's
  other sole 235-322 N where 764, but the walk's own peaks rose (head 597 ->
  3046, a hand 1840 -> 11002) and moves, reverse and the weave fell, the pins on
  and off a pass; the clearance on a quintic and the swing's spring eased in
  from the release - the walk's peaks 0.85-0.9 of before, the weave's hand 13 ->
  8.5, but a stop's head 836 -> 6276 m/s^3 and the robot's walk 3.25 off, on
  stilts.
- A row's blend is a straight line (`latent.step`): the rate steps at both ends,
  and the damper's ask with the rate - at the sit's command the trunk's turn
  asked 0 -> 9.2 rad/s^2 in a pass, both soles' centres of pressure -11 -> 83
  mm, on their toes. Over five wobbles each peak is one event (turns 6.3-6.6 at
  5.54 s, the weave 12.7-13.0 at 4.50); at wobble 0:

  | blend | turns | spin | weave | chair | hop down |
  | --- | --- | --- | --- | --- | --- |
  | straight, the rate asked (as is) | 6.5 | 5.9 | 12.9 | 14.4 | 18.7 |
  | straight, the rate not | 8.2 | 6.0 | 12.8 | 5.1 | 15.9 |
  | smoothstep, the rate asked | 12.3 | 1.5 | 10.6 | 14.1 | 16.1 |
  | quintic, the rate and acceleration | 12.0 | 1.7 | 12.1 | 31.4 | 18.2 |
  | quintic, neither | 12.7 | 1.8 | 13.0 | 13.1 | 18.8 |

  The straight blend's rate not asked: the bench 63 -> 65 of 93 scenes (the
  slick patch 3 of 3), walking shoves 29 -> 30, the robot's walk the same to the
  digit, but `walk_turn_right_at_0.69` 12 of 13 wobbles - stepping in place
  after the push, a landing at 912 N bounced both soles off the floor. Not kept;
  the turns' peak is the let-go, moved by each.
- The robot's head and arms are the step's reaction masses for the pelvis's and
  trunk's turns (W_TURN 30, W_POSTURE 1; at W_TURN 0 the neck's worst error 1.82
  -> 0.16 rad). Seated, the neck 1.74 rad off the posture for 6 s, the neck's
  drive asked 2.1-3.9 times the clamp, 40 % of the chair scene's passes; at a
  hop's takeoff 2.11 rad at 33 rad/s. The robot's walk asks no upper drive past
  0.3 of the clamp. Not kept: the neck and head held as turns - the shoulders
  took the reaction, 3.3-3.9 % of the passes past their clamps, 69.6 times at
  worst, a hand's peak on the chair 22 091 -> 37 818 m/s^3. Seated, the cause is
  the robot's pelvis turn: without the trunk's the neck still 1.73 rad off;
  without the pelvis's the robot fell before sitting.
- Seated, only the robot's thighs bear, their touch points side by side
  (`borne`: a point each): the seat gives the step no pitch moment, the turns'
  asks met by the plan's opposite, -3 to -15 rad/s^2 asked, +2 to +5 planned.
- Kept: an ask the robot's drives cannot carry shrunk as one toward asking
  nothing (the weight borne, every acceleration zero: the same rows solved
  again, `shrunk.shrunk`, wbc_shrunk.c) as far as brings every torque within the
  clamp, in place of the clip after the solve - the largest s in [0, 1] along
  u0 + s (u1 - u0) with every drive within the limit, closed form a drive; the
  robot's `over` and WEP's grant the ask's, before the shrink. The robot's walk
  the same (0.70 m/s, 408 J/m, 2.51 off; 12 of 16 001 solves shrunk, to 0.21 at
  the least); the 22 held scenes 66 of 66 at three wobbles; a hop down's hand
  18.7 -> 11.1, the chair's 9.3 -> 5.7, turns 6.5 -> 3.8, a spin 5.9 -> 4.4, a
  start 1.6 -> 1.4, the chair's head 11.6 as before; the weave's hand 13.0 ->
  17.9: at 4.48 s the weave's hurried swing asks the left hip 10.7 times the
  clamp and the balance's ask goes with the swing's, 0.09-0.5 of the full ask
  over 60 ms (the weave's 99th percentiles 856/1353 -> 810/1259). A hop down's
  shrink is the neck's 19 of 19 passes, the head the reaction mass of the
  robot's turns, 5 passes to 0. A pass 1.14 -> 1.70 ms in python, the C tick 25
  -> 35 us a sole swung, standing the same.
- Not kept: a contact's hold in the step grown with the felt force, nothing at 5
  N to whole at a tenth of the robot's weight, in place of the switch at 5 N:
  the chair's 99th percentiles the same (pelvis 291, head 1109 m/s^3), the bed's
  up (634 -> 893, 962 -> 1468); the walk the same.
- The chair's worst head jerk (6945 m/s^3 at 1.10 s, the sit's first passes)
  sits on the neck at 1.04-1.14 of the clamp, the head the step's reaction mass;
  the law's setpoints and feeds are smooth through the jerk, the loads on the
  robot's soles swing 125/90 -> 91/138 N a pass. Not kept: each drive drawn to
  the clamp in the rounds by a row whose weight grows with the overshoot
  (nothing at the clamp, whole a tenth past the clamp): the robot's head nodded
  8 deg walking where 2, the weave's 99th percentiles 856/1353 -> 1155/2263, the
  turns' 391/430 -> 446/648, the chair's the same.
- The robot's head at a stop (the stop ending the walk, a reverse, a sprint):
  the neck nods 101-105 deg in 0.15 s, the neck's drive at 25 N m, at the WEP's
  51.3 chattering 50 either way at the nod's end. At the last landing of the
  robot's brake the capture point is inside the soles, the step's strides 1 to 0
  in a law pass, the rounds' answer the neck at 268 rad/s^2 where the
  projection's was -0.3; the turns' rows asked 4-7 rad/s^2 then. Not the cause:
  the law's 3 ms hold (solved every pass, the same peaks), the robot's drawing
  (the head within 1 mm and 0.65 deg of MuJoCo's), the floor's boxes (the slab's
  top a plane, bit for bit).
- Who pays at a stop: the robot's rounds solve round what the soles' bounds clip
  and trade that among the rows, the cheapest the neck (W_POSTURE among W_TURN
  and W_COM). At the reverse's stop the rows ask the landed sole to pull, -71 to
  -224 N in 0.1 s - the knees' row the most (-210 -> -44 N without the row), the
  turns' and the posture's next (-90, -91), the settle, contact damping,
  momentum and height none -; the clip lets the sole go and the moment left is
  the neck's at 268 rad/s^2, the arms' 15-38, the spine's 0. On the python twin,
  whose errands are the C's to the digit (the neck's widest nod walk, reverse,
  sprint, spin, weave, deg; a hand's peak walking, m/s^3; errands of 19):

  | what the robot's soles cannot give | neck | hand | errands |
  | --- | --- | --- | --- |
  | traded among the rows (as is) | 101/105/102/52/62 | 3 679 | 19 |
  | the rows', the robot's strides handed over at omega (C) | 22/92/53/-/- | - | 18 |
  | the robot's inertia's while the soles alone bear the robot (C) | 0/15/0/0/17 | - | 14 |
  | the robot's neck and head at W_TURN | 0/3/1/0/3 | 13 332 | - |
  | the robot's upper body kept as first asked, soles alone | 0/1/0/0/16 | 2 334 | 16 |
  | that, a prop's bearing held over 1/omega | 0/1/0/0/16 | 2 334 | 16 |
  | the robot's neck and head alone kept | 0/2/1/0/16 | 13 521 | 15 |

  Handed over, the robot's backing to the bed drifts 0.75 m aside in 2.75 s; the
  inertia's, W from a stop takes 1.02-1.03 s (1.0) and a chair's seat bears 0.35
  of the robot. The robot's upper body kept, the walk as before (ortho 50 of
  50): backing, the yaw the arms bore yields - the heading -2.35 -> -1.82 rad,
  0.22 m/s for 0.15, into the chair's side -; lying back, the bed's touch lost
  two passes and the soles took 225/116 N; kept with a seat bearing the robot,
  the seat's two points side by side giving no pitch, the robot slid off.
- The stop's nod bisected (`play_walk` on the robot's law in C, the head against
  the torso): 0.1 deg at 1c05786f, 101.2 at 1f1d039d, the branchless control
  pass - the neck cut from the step only under 0.05 of the rhythm's gain, a
  brake's 1.000 all through. Before that pass `no_stride` let the neck go in a
  brake by name.
- The robot's neck let go through a brake (`motion.control`: the rhythm told to
  run, held to the landings' footprint, told no drive) and a sole asked up off
  the floor only once the other bears as much of the robot (`poise.stands`,
  wbc_stride.c): the head's widest nod, walk 101 -> 1.3 deg, sprint 102 -> 1.4,
  the reverse's stop 105 -> none (36.7 mid-gait, as before), start and stop 6.6
  -> 4.1, a spin 53 -> 34, bed 29 -> 0.3, bed_rise 29 -> 7; the walk the same
  (0.70 m/s, 409 J/m, 2.55 off). Without the guard play_about's stop let go a
  sole bearing 196 N of the robot, the other 43, and the robot fell at 8.8 s.
  Not kept: let go wherever the robot's rhythm was told no drive - a hop's stand
  sank the robot in a replay; the head's yaw let go with the neck - the chair's
  dock put the robot's hand on the loft, 0 of 5 starts.
- The robot's friction by heading: with the sole friction pyramid aligned to
  world x and z, walking straight at 22.5 deg spiked head jerk to 2 598 m/s^3
  (pelvis 1 792) where 0, 90 and 180 deg stayed near 865-937 m/s^3 (earlier at
  45, -45 and -135 deg: 2 499, 2 276 and 2 252 vs 585, 597 and 576). Replacing
  the world-axis square with a sixteen-sided pyramid rotated to each standing
  sole's horizontal floor frame (`rounds.floor_frame`, `rounds.CONE` in
  `within.bounds` and `wbc_rounds.c`, inscribed via `grip * COS16` in
  `grip.sloped` outside the dry envelope), circular radial cones with
  two-tangent striding projection (symmetric `+-pi/8` wedge in floor-supported
  double support `up @ u > g / 3` when `fh * cos(pi/8) > mu * fy`, single
  tangent + second tangent after moments settle otherwise) in
  `rounds.faced`/`taken`, `clipped.bounded`,
  `clipped.pushed`, `wbc_rounds.c` and `wbc_cone.c`, and floor-frame corner
  pyramids in `wbc._held` / `wbc_stack.c` makes single-step torques rotationally
  invariant within 1.1e-11 N m across 0, 11.25, 22.5, 37, 45, 90, -45, -135 and
  180 deg under saturated friction (`mu = 0.15`; within 3.0e-12, taken 1.1e-11,
  clipped 5.0e-12 N m). Steady-walk head jerk holds 868-940 m/s^3 across 0,
  22.5, 45, 90, -45, -135 and 180 deg (pelvis 812-885, distance 9.28-9.31 m),
  dry forward-to-reverse braking drops to 0.36 deg / 8.2 deg/s / 561 deg/s^2,
  and every scene holds (`test_scenarios` 40/40, `test_errands` 21/21,
  `test_chair_seated` 5/5, `test_wasd` 30/30, `test_ortho` 34/34,
  `test_floor` 19/19, `test_wbc_core` 32/32, `test_wbc` 6/6).
- Mid-stride forward-to-reverse braking (`W -> S`, `Shift+W -> S`, dry and ice):
  previously `w_up[0]` zeroed `Ms[neck, :6]` while braced and dropped spine,
  waist and leg coupling from `tau_cv[0]`, leaving the neck nodding up to
  6.17 deg / 168 deg/s / 9 852 deg/s^2 on dry floor (3.18 deg / 27 deg/s /
  1 888 deg/s^2 on ice) and shoulders flailing at 392 deg/s. Replaced with a
  smooth rational neck drift cap (`NECK_DRIFT` from `compile._loop_gait`,
  0 when braced) plus contact-preserving full-body Newton-Euler inertial
  cancellation `(tau_s0 + M[neck, :] @ qacc) - Ms[neck, :] @ qacc_s`
  (`machine.law.brace`, `wbc_brace.c`) so lying contacts stay balanced while
  braking whip is cancelled, and grip-squared reversal arm bracing
  (`ARM_BRAKE * grip_s^2 * w_back` in `machine.law.upright`, `wbc_upright.c`)
  so arms brace on dry reversals and stay free as reaction inertia alongside
  the slippery-floor crouch on ice. Worst peaks across five dry transitions drop
  to 0.39 deg / 10.0 deg/s / 629 deg/s^2 (shoulders 150 deg/s) and on ice to
  0.10 deg / 0.6 deg/s / 76 deg/s^2 (shoulders 79 deg/s); `floor_rest` residual
  velocity stays 0.8 deg/s (`test_wasd`, `test_errands`, `test_floor`,
  `test_chair_seated`, `test_scenarios`).

## The anti-spasm insert

The insert's stages measured on the robot: [insert](insert.md).
