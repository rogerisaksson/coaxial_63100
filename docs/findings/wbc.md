# Findings: the whole-body stack

The whole-body stack (`machine/stack/wbc.py`) on the solver
(`machine/stack/qp.py`), measured by `tools/sim/wbc.py` in a world without
buses. The board's findings: [FINDINGS](../FINDINGS.md); the robot's steps on
the latent loop: [orthokinematics](orthokinematics.md), [wrench](wrench.md).

## Solver

Goldfarb and Idnani's dual active set, one QR refactor a change: KKT 3.8e-12
on 1000 random QPs; warm 0.3 ms, cold 5 ms. Failures on the stack, each
handled in `qp.py`:

| Failure | Handling |
| --- | --- |
| a level's tie-break at 1e-8 (condition 1.6e8) found infeasible, z = 0 meeting every row | tie-break at 1e-6 of the level's curvature |
| rows met to 1e-9 by the level above, past what the null space can move | clipped at zero |
| a row in the span of the held ones, 2.4e-6 over: the row's dual step drove the multipliers to 1e15 | met under 1e-5 |
| rows 5e-17 to 327 long failed the interior point | scaled to unit norm |
| rows a level held with a positive multiplier left as inequalities below the level: no interior, both methods failed | joined to the equalities, judged by the task's own multipliers; the tie-break the levels below at 1e-3 |

## Levels

Each level's content and the failure behind the placement:

| Task | Placement | Failure elsewhere |
| --- | --- | --- |
| angular momentum, bled at 3 /s | form's level | at 10 /s under the CoM: both soles' CoPs pinned to the edges, flipping each 50 ms |
| swinging sole | beside the turns | above them: the pelvis pitched 4 -> 25 deg in 0.1 s to throw the foot |
| height | under the turns; the weight within 3 m/s^2 on the balance's level | on the balance's level: standing knees straightened 6 -> 1 deg |
| CoP margin | the swing's level | on the balance's level: corners frozen at the friction's edge, no sole rose |

## Standing on torque

Gearbox drag 1.2-2.2 N m (`physics.BACKDRIVE`) on pure torque: CoM creep
5 mm/s, 24 mm of the creep an ankle's deadband at the law's gain. The drives'
PD at half `servos.SERVO`'s kp round a reference integrated from the stack's
accelerations: 0.3 mm in 2 s.

## Shoves

0.12 s on the trunk from 8 ways, stood of 8:

| N | stack, no step | stack, stepping |
| --- | --- | --- |
| 38 | 8 | 8 |
| 60 | 8 | 8 |
| 80 | 4 (the sides, the back diagonals) | 7 |
| 100 | 2 (the sides) | 7 |
| 120 | 0 | 3 |

Spread polar, each way at three moments 35 ms apart, 24 shoves a force: 60 N
24 of 24 with no step, 80 N 24, 100 N 20, 120 N 16 (ZMP margin 5 mm, capture
margin 5 mm).

- A sole the stack loaded that bears nothing swings (`leap.standing`).
- WEP granted every drive: the thermal observer ignored, a blown MOSFET
  before a broken robot. The neck's and head's ranges the stack's own
  (now `drives.TRAVEL`): unbounded, the head, neck, elbows and shoulders ran at
  the stacks' 51 N m, 6.4, 3.4, 2.1 and 1.3 times the clamps, swung as
  weights. Granted the legs and trunk alone: 100 N stood 7 of 8 where 8, 120
  N 3 where 4.

## Step

| Fault | Measured | Fix |
| --- | --- | --- |
| sole unloaded 50-200 ms before rising | still bore 54 N (`mjcf.SOLE_S` keeps a still sole pressed); took 280 N back as the body leaned onto the sole | lifted at the call |
| straight knee lifts the sole only to second order | asked up 17 m/s^2, given 1.5 (0.09 of the row in the null space below the contacts) | the knee folded 45 deg over the leg's line |
| swing path at 400 and 40 | lagged 11 cm in a 0.2 s step | 1600 and 80: 100 N stood 8 of 8 where 4; 900 and 60: 7 |

A step on the stack costs 1.6-2.6 ms in Python.

## Walk

`tools/sim/wbc.py --walk`, 0.5 m/s at 0.5 s a step asked, up through 16 steps
in 8 s:

| Variant | m/s | J/m |
| --- | --- | --- |
| drives' PD at SERVO_SHARE everywhere | 0.25 | 705 |
| drives' PD at 0.1 of kp | 0.29 | 637 |
| no PD | 0.30 | 592 |
| double support 0.1 s | 0.30 | 1015 |
| double support 0.03 s, pace priced each interval | 0.36 | 746 |
| double support 0.03 s, pace priced at the end (kept) | 0.31 | 792 |

- A standing leg's PD round the integrated reference fought the stack (an
  ankle +15 N m against -11): kp at a tenth there (`se2.STANDING_KP`).
- The landing sole comes down toe base first at 0.39-0.47 m/s; the impact
  lifts the body off the trailing sole within a millisecond.
- In single support the stack's plan flips from one millisecond to the next
  among three solutions, the turns' errors 0.6 and 0.4 deg and the angular
  momentum steady: the rows the levels hold change each step.

| Heel / toe base, N | Right ankle, N m | Rows held, L1 / L2 | L2 slack |
| --- | --- | --- | --- |
| 165 / 149 | +7.7 | 2 / 7 | 0 |
| 39 / 274 | +29.6 | 0 / 8 | 0 |
| 289 / 0 | -16.6 | 6 / 7 | 1.4e-2 |

## The chain in C

`wbc/` on the arrays `tools/cores/model.py` writes from the compiled figure
(34 links, a degree of freedom each, the pelvis floating: screws, spatial
inertias with the rotors' armatures, stops), against MuJoCo at 40 random
configurations (`tests/test_wbc_core.py`):

| Quantity | Worst apart |
| --- | --- |
| a body's frame | 1.0e-15 m |
| mass matrix, the armatures on the diagonal | 4.6e-14 |
| bias C u + g | 1.7e-13 |
| a point's Jacobian, w and v in the world | 1.7e-15 |
| a step - pose, M, bias, both soles' Jacobians - on this host at -O2 | 14.5 us |

- The pelvis's twist is the pelvis frame's (w, v); MuJoCo's free joint
  carries v in the world and w in the body, so M = T^T M_mj T and the bias
  takes M_mj dT u beside h_mj. Both presets build the chain at 0 warnings.

## The loop in C

`wbc_stack.c` over the chain: the torques of the drives and the held joints
the unknowns; the soles standing still and the dynamics make every
acceleration and each sole's wrench affine in the unknowns (M's Cholesky, the
contacts' Schur complement); the levels of `machine.stack.wbc` in the null space
of those above - a small level by a Gram matrix damped at 1e-6, the last by
normal equations; the polytope on the drives' loads, the lowest level scaled
back first, then a hard clamp.

| Measure | Result |
| --- | --- |
| standing, asked to stay: the loop's torques against `machine.stack.wbc.step`'s | 0.01 N m apart, the largest 2.9 |
| a tick: pose, M, bias, centre, the contacts, 4 levels, the clip; this host at -O2 | 125 us |
| in MuJoCo on the loop, 3 s | stood, tilt 0.8 deg, drift 28 mm |
| shoved 60 N from behind | stood, tilt 1.5 deg, no step |
| shoved from 8 ways at 60 / 80 / 100 / 120 N, WEP: stood of 8 | the loop 7 / 4 / 0 / 1; the stack 8 / 7 / 7 / 3 |

### The drives' own loop under the loop in C

`motion.drives` and `CTRL_ESO` (`tests/test_ctrl_core.py`): Han's extended
state observer on a joint's angle about the loop's planned acceleration, the
drive's own residual taken off the torque, the inertia the loop's own
(`jeff`, 1 / B_jj under the body and the contacts). `tools/sim/wbc.py --inner
none|pd|eso [--eso-wo]`, standing 6 s on the loop, the centre of mass over the
last 2 s:

| Inner loop | stepping: creep mm/s, drift mm, tilt deg | capture point alone |
| --- | --- | --- |
| none, the torque as asked | 3.06, 33.6, 1.9 | 1.33, 16.4, 0.9 |
| PD round the integrated reference | 1.73, 36.2, 0.9 | 1.39, 24.7, 0.6 |
| ESO at 100 rad/s | 1.55, 21.5, 0.7 | 1.69, 18.6, 0.7 |
| ESO at 400 rad/s | 1.64, 20.6, 0.7 | 1.69, 18.6, 0.7 |

- Standing, the observers see 0.1 N m: the joints hardly move, the drag is
  stiction without a signal. The measure that separates the three is a walk,
  where every joint reverses against the drag each step.
- The walk on the unconstrained stack falls at the first step with each inner
  loop, tilt 25 deg at 1.7 s; the python stack walks 1.88 m, 0.31 m/s,
  792 J/m. Next: the centre of pressure, the friction cone and the stops as
  rows held at a bound.

### The bounds as inequalities

The loop's bounds - the loads, the vertical acceleration's band, a sole
pressing, the sole's cone, torsion and centre of pressure, the stops - are
inequalities in every level, solved by a primal-dual active set (exact
equality-constrained solves by Schur complement, the set warm across ticks, at
most 20 changes a level); the four ways tried before the active set are in git
(held rows scaled, batch saturation, level scaling, ADMM at 30 iterations:
1.07 N m off standing).

| Measure | Result |
| --- | --- |
| standing, asked to stay, against `machine.stack.wbc.step` | 0.01 N m apart, no bound at the edge |
| a tick on this host at -O2 | 205 us |
| in MuJoCo, 3 s | stood, tilt 0.3 deg, drift 25 mm |
| shoved 60 N from behind | stood, tilt 5.8 deg, no step |
| the walk | 4 steps, down at 2.8 s; the python stack 16 steps |

- The python stack walked while the loop shadowed every tick on the same
  state and ask: in double support 0.8 N m apart (median; 3.3 at most), in
  single support 23 N m (median; 65 at most) with the swing beside the turns,
  29 under them, the standing sole's load 59 N apart at most. One tick dumped:
  the same net force on the sole, the centre of pressure 7 cm apart, and so the
  ankle's, knee's and hip's torques 17-28 N m apart; the stack's active rows all
  corner pyramids (one corner unloaded, three on their faces) - the stack's
  corner forces are variables the 6D wrench has not. Next: the corners' forces
  as the loop's variables beside the torques, the pyramids the loop's bounds.

### The corners' forces as variables

Each standing sole's four corner forces, as the python stack has them: the
wrench's least-norm split among the corners plus six internal forces, variables
beside the torques; the pyramids (four faces and pressing a corner) and the
centre of pressure's margin bounds on the forces; their regularisation on the
twelve components.

| Measure | Result |
| --- | --- |
| standing, asked to stay, against `machine.stack.wbc.step` | 0.00 N m apart |
| a tick on this host at -O2, 37 variables, 134 bounds | 415 us |
| shoved from 8 ways at 60 / 80 / 100 / 120 N, the MPC's steps, WEP: stood of 8 | 8 / 4 / 3 / 2; the stack 8 / 7 / 7 / 3 |
| the walk | 13 steps, 0.51 m, 0.12 m/s, down at 7.3 s; the stack 16 steps, 1.88 m, 0.31 m/s |
| shadowing the stack's walk, double support | 0.4 N m apart (median), 0.7 at most |
| the same, single support | 25 N m (median), 108 at most |

- The ask of one single-support tick cut down: as made 49 N m apart; without
  the swing's rows 4.9; without the fold 6.5; without both 4.5; the turns, the
  centre of mass, the posture, the momentum and WEP taken out in turn leave
  5-6. Both solvers meet the tasks alike there (the centre of mass's
  acceleration, the turns within 0.5 rad/s^2, 1 of 17 m/s^2 of the swing, the
  posture 141-146 rad/s^2 off): the 45 N m is in how the saturated swing's
  compromise is spread over the joints, decided by which pyramid faces are
  active - the stack's six at the centre-of-mass level (activated by the
  stack's 1e-3 tie-break toward the lower levels and held below), the loop's
  none. Both of the stack's rules tried in the loop: the bounds held below the
  level that presses them, 35 N m apart (median); the tie-break, 27.5, and the
  loop's own walk 6 steps where 13. Neither kept. Open.

### The active set given room

The active set's 20 changes a level ran out in every swing and left bounds
broken by up to 1 600 (unit rows); at 80 changes a level the bounds hold
(1e-9) and no level runs out.

| Measure | Result |
| --- | --- |
| the walk, 8 s at 0.5 m/s asked | 17 steps, 1.08 m, 0.18 m/s, 2944 J/m, stood; the stack 16 steps, 1.88 m, 0.31 m/s, 792 J/m |
| shoved from 8 ways at 60 / 80 / 100 / 120 N, stood of 8 | 7 / 5 / 2 / 0; the stack 8 / 7 / 7 / 3 |
| a tick standing | 410 us; a swing's tick 20-90 changes of the active set |

- Shadowing the stack's walk tick by tick, WEP off for both: 16 N m apart in
  single support (median; 21 with WEP: each solver's own WEP history differs),
  0.04 in double; the loop chatters less (0.75 N m a tick against the stack's
  2.9), achieves more of the swing's ask (7.8 of 34 m/s^2 against 5.6) and
  draws more torque (|tau| 40.5 against 33.3). The lower speed of the loop's
  own walk, and so most of the J/m (the housekeeping and the copper a second
  over fewer metres), is the next measure: each solver's own walk.

### The loop in the stack's own space

The loop reformulated with the python stack's variables - every acceleration
and each standing sole's corner forces in shares of the robot's weight - the
dynamics' undriven rows, the held joints and the standing soles exact as level
0, the levels below in an orthonormal null-space basis cut per level, each
solved by Goldfarb and Idnani's dual active set (a bound in the span of those
held moves the duals alone), with the stack's two rules: the levels below
weighed 1e-3 into a level's flat directions, and a bound held with a dual over
1e-2 kept as an equality below (1e-7 fell at 38 N, 1e-1 felled the walk).

| Measure | Loop | The python stack |
| --- | --- | --- |
| the walk, 8 s at 0.5 m/s asked | 16 steps, 1.58-1.65 m, 0.26-0.27 m/s, 739-768 J/m, tilt 1.4 deg | 16 steps, 1.88 m, 0.31 m/s, 792 J/m |
| shoved from 8 ways, stood of 8: 38 / 60 / 80 / 100 / 120 N | 8 / 7 / 6 / 0 / 0 | 8 / 8 / 7 / 7 / 3 |
| WEP used over a polar's 8 shoves, 100 N | 1.1 s | 12.7 s |
| shadowing the stack's walk, single support | 8.2 N m apart (median), chatter 0.73 N m a tick, swing 4.6 of 34 m/s^2 | chatter 2.9, swing 5.6 |
| a tick on this host at -O2, 63 variables | 1470 us | - |
| standing, asked to stay | 0.00 N m apart, level 0 met to 5e-8 | - |

- What each change bought, measured on the loop's own walk: the stack's
  variables alone (the torque space left) quietened the arms' structure but
  fell at 4 steps; level 0 all but unregularised and the forces in shares of
  the robot's weight, 7 steps at 0.39 m/s; the null basis in place of the leaky
  projector, exact levels but an explosion where a bound's reduced row vanished;
  Goldfarb-Idnani, convergence but 6 steps; the tie-break, the arms following
  the trunk (shoulders 4 N m, 1 % at the clamp, where 10-20 N m at 16-42 %)
  and the walk whole with the band back on.
- Tried and dropped, each measured: the band and the margins soft through
  slacks together (the walk fell at 2.6 s, with the band at 1000 m/s^2 by
  mistake at the time); the tie-break at 1e-4 (both fell); no tie-break
  (both fell); bounds never held below (both fell); a bound freed barred
  from returning (bounds left broken).
- Open: the tick 2.1 ms here (the tie-break's rows, every bound projected
  into each level's coordinates), the tick's cycles on native and Renode
  unmeasured.
- The loop granted WEP a tenth of what the stack did (0.2 s of 12.7 over a
  polar) because `tools.sim.wbc` built a `Core` a tick, and a `Core()` clears
  the loop's memory: the loads WEP is granted on and the warm set. One shared
  core (`tools.cores.wbc.shared`): at 100 N WEP 18.9 s (the stack 21.3), 5 of
  8 stood (4; the stack 7), the walk 1.91 m at 0.32 m/s and 671 J/m as
  before.

### The observer under the walking loop

The loop's walk, 8 s at 0.5 m/s asked, with each inner loop (`--inner`):

| Inner loop | Walked | m/s | J/m | Tilt, deg |
| --- | --- | --- | --- | --- |
| the torque as asked | 1.87 m | 0.31 | 668 | 1.6 |
| PD round the reference integrated from the loop's accelerations | 1.58 m | 0.26 | 768 | 1.5 |
| ESO at 100 rad/s, the drive's residual taken off | 1.89 m | 0.32 | 655 | 1.2 |
| ESO at 400 rad/s | 1.91 m | 0.32 | 634 | 1.2 |

- Where the joints reverse against the drag every step the observer pays
  off: a tenth more speed and a sixth less energy than the PD the stack walks
  on, and under the stack's own 792 J/m. Standing, the observer saw nothing
  (0.1 N m); the walk was the measure.
- Shoved from 8 ways with the observer under the loop, stood of 8: 38 N 8,
  60 N 8 (straight behind too, where the PD fell), 80 N 7, 100 N 4 (the PD 0);
  the stack 8 / 8 / 7 / 7.

### The margins soft

Under 100 N the stack and the loop part at 1.08 s on the same state: the
loop's head, neck and shoulders at their peaks (51 N m, the sign turning
every 10 ms), the active set 34-41 bounds to the stack's 22-29, the turns
unmet by 5-60 rad/s^2 - and the robot stays in double support on one sole's edge
where the stack steps. The stack's centre-of-pressure margins are soft (a
slack each on the turns' level, weighed 1e3); the loop's were hard, so with
the centre of pressure at the margin only the head and the arms were left
to turn the robot. The margins soft the same way (WBC_S slacks), the
band hard as before:

| | Hard margins | Soft margins | Stack |
| --- | --- | --- | --- |
| 60 N stood of 8 | 8 | 8 | 8 |
| 80 N | 7 | 8 | 7 |
| 100 N | 5 (WEP 18.9 s) | 7 (WEP 0.6 s) | 7 (WEP 21.3 s) |
| 120 N | 0 | 1 | 3 |
| Walk 8 s, ESO | 1.91 m, 0.32 m/s, 671 J/m | 1.94 m, 0.32 m/s, 325 J/m | - |
| Walk, PD | 1.58 m, 0.26 m/s, 768 J/m | 2.31 m, 0.38 m/s, 265 J/m | 792 J/m |
| Walk, the torque as asked | 1.87 m, 0.31 m/s, 668 J/m | 1.91 m, 0.32 m/s, 309 J/m | - |
| Tick here, standing / single support | 1.9 ms | 2.1 / 2.1 ms (cold 2.3) | 10-20 ms |

- Half the energy a metre with the whole sole to stand on: the ankles no
  longer fight the margin every step.
- The slacks' own non-negativity (ids 5000+) sits at zero whenever a margin
  is slack-free: left out of the bounds counted at their edge.
- At 120 N the robot falls 7 of 8 where the stack 5: open.
- The slacks' rows weigh sqrt(1e3) and set the level's scale, so the robot's
  form below enters the turns' level at a swinging sole's own weight where the
  stack has the form at 1e-3. Standing on one sole the loop meets 15 of
  115 m/s^2 of a sole asked back, the stack 97. The slack scaled to a unit row
  instead - the same problem, the stack's tie-break - the loop meets 93, and:

| On the loop, inner loop PD | Slack rows at sqrt(1e3) | The slack scaled |
| --- | --- | --- |
| Walk, 8 s at 0.5 m/s asked | 2.47 m, 0.41 m/s, 259 J/m | 1.64 m, 0.27 m/s, 798 J/m |
| Stood of 8 at 38 / 60 / 80 / 100 / 120 N | 8 / 8 / 7 / 2 / 0 | 8 / 7 / 6 / 6 / 0 |
| WEP over the 100 N polar | 1.4 s | 21.1 s |
| Three hops at 10 m/s^2 | 10.3 deg | 17.7 deg |

- The economy of the robot's walk on the loop is the form's weight on the
  turns' level, not the margins' softness: the stack's own walk is 792 J/m.
  Not kept; the hops at 14 and 18 m/s^2 fall either way.
- On the gearboxes with play (drives.md, A printed box's play) the loop with
  the observer stands 8 of 8 at 100 N, with the PD 2.
- The loop's state was 1 174 KB in doubles (`wbc_stack_t`): the
  levels' rows and tie-breaks 266 KB each (5 x 96 x 71), the bounds and the
  reduced rows 89 KB each (160 x 71), ten 71 x 71 matrices 39 KB each. The
  H753 has 1 MB in all, 512 KB the AXI SRAM the big buffers sit in.

### The loop's diet

591 KB, the tick 2.0-2.1 ms as before, the suite, the walk and
the 100 N polar as before:

| Gone | KB | How |
| --- | --- | --- |
| the tie-break's rows below, projected | 270 | each row projected once, the row's curvature summed into a scratch, weighed once the largest column is known |
| four levels' rows | 213 | one level laid at a time into `la`, a solve laying each level needed (`relay`) |
| the curvature H | 39 | formed in K's own storage |
| the next basis | 39 | built where the level's rows were, those in `qq` by then |
| a Gram scratch | 18 | unused |

- Tried and dropped: the rows in floats, the arithmetic in doubles (the
  level's, the bounds', the bounds' reduced, 117 KB): standing exact, the
  walk fell at the first step - a bound's violation on O(10-100) variables
  carries 1e-5 from a float row where the active set judges at 1e-7.
- The bounds reduced only as they enter the set, the violations checked in
  full coordinates (`reduced`, `gs`): 541 KB, the tick 1.6-1.7 ms (2.0-2.1),
  the polar and the walk as before.
- The active set capped at WBC_SMALL (48) a level - 42 seen at most under
  100 N - and the orthonormalised rows at the reduced dimension: 473 KB
  (471 on the M7), under the AXI SRAM's 512.

### The loop on the image

Device 13 op 0 ticks the loop on the model's stand (`cmd_wbc.c`). The state
lives in the acquisition ring while the loop ticks (`Board_DaqLend`: the ring
480 KB, lent idle and emptied; 471 + 448 KB never fit the AXI's 512), the
body's 31 KB in DTCM. At Renode's own 100 MIPS - the DWT counting virtual
time, 4.75 cycles an instruction - a tick is 124.9 M cycles cold and warm
alike (4 passes, no bound held on the stand): 26.3 M instructions, 55 ms on
the M7 at one a cycle against the 1 ms of a 1 kHz loop; the Release image
24.9 M, 52 ms. The image's torques are the host loop's within 1e-3 N m. The
gap is the formulation's cost, not the memory: five dense levels over 71
variables, each relaying the levels below.

## The Schlesinger transport against the support polygon

The Hitchin bus's sliding-contact transport (TODO 16) run offline on 8 s of
the robot's walk: each insole patch a pole z_i = lever arm times exp(j bearing)
about the robot's CoM on the ground plane, the residue the patch's MuJoCo wrench
in units of the robot's weight (306 N; raw newtons diverge - the brackets are
bilinear), d mu_i = 0.98 sum_j [mu_i, mu_j] Re d log(z_i - z_j) with se(3)* read
as twists by the Plucker pairing ((m, f) <-> (f, m)), poles within 0.025
clamped, |d log| capped 0.2 a pass, Jacobi (updating in sequence broke the sum
24.5 N), re-seeded from the truth when the bearing set changes (72 windows, 7
928 passes). Measured: the sum of residues is conserved to 5e-13 N - the one
hard guarantee, exact by antisymmetry; the transported allocation tracks the
walk's true transfer no better than a frozen one (RMS 94.4 vs 91.5 N a patch,
worst 305 vs 303) - walking's redistribution is willed, heel to toe and leg to
leg, not isomonodromic -; and the transport knows no inequality: 35.7 % of
transported patch wrenches sit outside the text's 0.65 cone (the truth 30.2
against that cone; the model's mu is 1.0), unilaterality unviolated here. So:
no substitute for the support polygon - the polygon (the capture point in the
hull, `errand.settled_on`; the cones) is the feasibility gate and stays; the
transport is an allocator between feasible allocations while patches slide,
under the gate, in place of a re-solved QP's jumping. In the loop (the python
twin, `pressed.patch`'s split pinned as the transport carries the split instead
of as felt, exec-patched): the low chair's sit never holds two contacts on the
seat (1 108 passes, max 1) - nothing to transport, outcome identical -; the
bed's lie does (mattress max 3, 642 multi passes) and the transport chatters
more than the felt pin on every patch - split change a pass p95 6.0 vs 4.6 N on
the mattress, the worst spike 93 vs 47, hands 4.1 vs 2.4 - the settle's
redistribution is willed too, and the transport holds stale shares the re-seed
then snaps. The felt pin stays; item 16's in-loop case needs the scoot's real
sliding (item 13) and the text's whole composite (the twistor's J beside
Re d log), not op 3 alone.
