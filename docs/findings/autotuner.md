# Findings: autotuner

The text as given (lisp/humanoid/meta_ast_autotuner.lisp), read by
`machine.texts.tune`: six classes, 33 keys (32 in the suite's names); the step's
numbers the text's own (lambda 0.08, a move 0.15 of a literal's scale, tol 1e-3,
four places).

- The robot's texts, the suite's and the gym's (20, given to the session as an
  argument, `tune.texts`): 554 literals, the gym's 199 bound to the suite's name
  voicing reads into the slot their clause lays (the clause compiled alone); the
  grammar names 173, a root walks 159, 100 move the robot by evaluation: in 32
  of the gym's 34 behaviours, 5 of 8 gaits, the 3 schedules, the 2 stunts. The
  rest no voice or phase of the robot's own reads, their columns 0. Of the
  suite's alone (331): 75 named, 18 live.
- The robot's walk (the gym's four streams) reaches 5, 3 live: the stand's axial
  spring 3000 and damper 600 (compliance, damping ratio), the step's lift 1.0;
  the lean's 0s have no scale. On the robot's loop: the centroidal pivot under
  15 mm on 54 % of passes, the friction cone 0.40 used, the peak 1.80 of the
  weight, the master bus's 12 J tank (wbc_bus.c) bled 161.7 J in 16 s: 13.47 of
  |r| 13.7 - the anti-spasm insert's tank at the floor through the robot's walk.
- The classes now read the cone's use for shear (|F_t| over mu F_n, each
  contact's own mu; slip reported) and the tank's bleed over capacity for
  passivity; the runway's and ice's numbers below were measured on slip and the
  robot's drives' J/m. The robot's vertical mode, fitted on the centre's
  acceleration, read the step's rate (1.86 Hz, zeta 0.003), not the contact's:
  not kept.
- The runway reaches 17, 3 live, each by the voice's rule: the nominal's stride
  on the robot's twist and thoracic lean -2.0 on the robot's pitch (unit 0.5),
  the catwalk's attack 1e-3 on the duck; a circumduction of 0 has no scale. The
  sit reaches 3, the hand-over's and descent's ms live.
- On the robot's loop (`tools/sim/tune.py`, the suite's harness, 16 s from 4 s,
  19 s a run) the walk with the runway's row: the centroidal pivot under the
  text's 15 mm on 55 % of passes, the median 12 mm - the robot rolls over the
  toes each step, no walk's invariant -; the load never under 0.698 of the
  weight (0.35), the feet never nearer than 12.6 mm (6.5), 274 mm of slip, 350
  J/m: |r| 4.074, the energy 3.50 of |r|. A run repeats to the last digit; each
  live literal a unit of the text's fourth place off moves |r| 0.002-0.009: a
  step's floor.
- Each step that lowered |r| on the runway raised the robot's landing (1.424 ->
  1.433-1.450 of the weight): the pivot bought with the robot's form. Held in
  the step (each form measure's measured gradient kept from growing,
  `qp.solve`), the trust region halved on a refusal; at half the region the
  tuner kept 640 -> 688 mm stride, lean 0.04 -> 0.0295, attack 105 -> 112.9 ms:
  the pivot's shortfall 1.73 -> 1.26, slip 274 -> 221 mm, landing 1.42 -> 1.41,
  350 -> 360 J/m, |r| 4.074 -> 3.926. From there no step keeps the robot's form
  (the landing's knee and load, the knee behind plumb) till the model's gain,
  0.0079, is under the 0.009 floor.
- The stealth crouch on ice (22 walked, 7 live): the robot's 1 747 J/m at
  0.13 m/s is 17.47 of |r| 17.47, the text's energy class the whole norm. The
  crouch's first step kept by 0.125 over the 0.118 floor bought 1 734 J/m with
  slip 81 -> 94 mm, on ice; then none past the floor.
- Any root run (`tools/sim/telemetry.py`), the classes over whatever bears the
  robot, the impact the world's peak load, the energy the robot's cost of
  transport (J a metre of the centre of mass's way over the model's 305.5 N):
  the runway's |r| 2.392, the same step kept (the peak 1.663 -> 1.596),
  converged. Run on every other root the step's literals reach, the
  omnidirectional schedule fell at 22.03 s: not written.
- The omnidirectional schedule (48 s, four morphs): 36 walked, 10 live, 5 of
  them felling the robot at 0.15 of their scale; the floor 0.209 over the
  model's best gain 0.173: nothing to resolve.
- The chair's sit: the descent's duration fells the robot at 0.15 either way;
  the hand-over's 320 ms moved 0.75-48 ms felled the robot 3 times in 7
  (6.46-9.87 s) and raised |r| the rest - the sit is chaotic in the hand-over -;
  under 0.4 ms the robot's law rounds the move away, the run the same bit for
  bit. The sit's |r| 8.23 is 8.23 of energy: a sit is no transport.
- At runtime (`machine.process.rcu`, `machine.process.tap`): the robot's walk
  linked passes as unlinked bit for bit, 6000 passes tapped, none dropped. The
  robot's raw pass copied in C beside the contacts' read, 26 us (numpy's gathers
  90, a per-pass sample 146); the hook 0.035 ms a pass median, p99 0.10, against
  the pass's 0.24 unlinked (interleaved on one load). Cooked off-core: force,
  slip and cone use as `mj_contactForce` and the robot's point's velocity give
  them, within 9e-16; the solver's velocity rows are the contacts' tangential
  velocity (2.7e-15 over 6384), the relative one on a moving prop.
- A table laid 0.04 s past the robot's lateral crossing (0.25 rad), both soles
  locked, the last blend done; minimum-jerk the target's rate leaving 0.0042 of
  the mean and arriving 0.0003, linear 1.0002 both ways.
- A table asked of a walk at 1.2 m/s waited 0.9 to 1.4 s, and one told first to
  lean back was not laid in 8 s, from any of 8 starts. While both soles stood
  the ZMP lay 0.8 to 3.1 mm past the edge ahead, where the law holds it, and the
  barrier let it past by nothing. With the law's own 5 mm (`poise.GATE_M`) every
  such pass is one to begin on, 9 % of a walk's for 0.6, and either lean is laid
  within 0.45 s.
- The robot's walk tuned while walking (`tools/sim/runtime.py`, the robot's loop
  a process apart, a window 6 s from 2 s past a table's laying, 9-10 s on the
  wall): |r| 5.66 (pivot 2.29, cone 0.40, peak 0.41, tank 5.14) to 5.06 in one
  step, the stand's axial spring 3000 to 3450 and damper 600 to 510, the step's
  lift 1.0 to 0.85; the tank bled 54.7 J a window for 61.7, 379 J/m for 388. The
  next step not kept: the robot's hip over stance, then the landing load worse,
  then under the floor. Held elsewhere on 39 roots and written, the walk on the
  robot's page (40 s) 401 J/m for 408, off a woman's walk 2.42 for 2.51, the
  knee at landing 31.3 deg for 32.7, behind plumb 10.9 for 10.7; but the wall's
  scenario no longer met (the scenario went -0.78 m): undone. A write is now
  held on the bench's scenarios and shoves too (`tune.benched`).
- Run again on main with the insert's comparator: the same step kept (|r| 5.66
  to 5.03), the next refused twice on the robot's unloading, then under the
  floor: converged; held on 39 roots and the bench (142 of 256 met as the texts
  are, all still met); written. The walk on the robot's page 402 J/m for 408,
  off a woman's walk 2.42 for 2.51, knee behind plumb 10.1 for 10.7, unloading
  0.665 for 0.68; the chair wobbled 57/265/14 fell/ok/short for 79/237/20. But
  test_errands' viewport bed no longer rose (doing bed_rest, green 3/3 without
  the write): undone. Three steps from the texts reached 4.82.
- Held strictly (no form measure growing at all) the step was 0: five form rows
  of noise-sized slopes over three literals; free, the step gained 0.47. A held
  measure now grows at most by the measure's own floor, as the verdict judges,
  and a slope counts only where the pair behind the slope moved the measure past
  the floor.
- A write is held on the suites the written files reach (`tools/sim/gate.py`: a
  worktree at HEAD, the relay as the files are and with the write, failing
  checks compared by name). On the bed-breaking step counts hid the break: the
  bare worktree failed the chair's rise (seated 1.48 s, never stood), the step
  the viewport's bed instead, one each. Refused, the write halves the move.
- Run with `host/lisp/humanoid/` scoped to the folder's 45 suites
  (`tools/dev/touches_machine.py`) and `gate.held` checking the candidate first
  (re-checking `HEAD` only on failing suites): `runtime.py --steps 8 --write`
  converged on `walk` (`|r|` 9.3817 -> 9.2473, tank bleed 85.07 -> 82.30 J, 405
  -> 403 J/m; stand axial stiffness 3000 -> 2775, damping 600 -> 560.963, step
  lift 1.0 -> 0.925). The full move held elsewhere (38 of 38 roots) and on the
  bench (159 of 159 met) but failed `test_errands.py` (low-chair rise in the
  room); halving rejected 0.5, 0.25 and 0.125 on `patch-stealth-crouch-on-ice`
  and `tree@-0.0002`, and passed every gate at 0.0625 of the move (38 of 38
  roots, 159 of 159 bench cases, 45 of 45 suites with 0 failing): written and
  committed to `host/lisp/humanoid/gait_base.lisp` (2985.9375, 597.5602,
  0.9953).
