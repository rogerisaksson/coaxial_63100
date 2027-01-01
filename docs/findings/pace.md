# Findings: pace

The robot's pace against real time on this laptop: a pass of the loop, MuJoCo's
step in the pass, the law's parts ported to C bit for bit, the page's tiers by
the machine ([body](body.md), [emulation](emulation.md),
[compiler](compiler.md)).

- The pass of the robot's worker walking, the laptop, two trees interleaved by
  process time: 1 680 -> 1 460 us, 0.60 -> 0.69 of real time, the trajectory's
  sha1 a pass the same over 9 s and the walk's smoke the same to the digit. The
  wear's window had stood the robot 0.9-1.3 s every 4 s: 8 000 steps of np.cross
  on 3-vectors (`wear._hemming`), in floats 250 ms, sysid's rows the rest. The
  referee's and the robot's edge's contact loops are arrays - a contact's force
  the rows of `efc_force`, the cone elliptic -, the props' ids and the robot's
  skin's looked up once, the heat's state arrays where lists went to and fro
  each step, `paired`'s index once, the shove's rows zeroed only while the shove
  acts. MuJoCo's step is 92 us of the pass; the robot's law 2.7 ms every third
  (`impedance.ask` 1.0, the wrench step 0.6, the sensing 0.4, the heat 0.2). The
  C step through the ctypes edge: 1 355 us a pass, 0.74; the law every fourth
  pass 1 180, 0.85; both 1 060, 0.94. CPython's JIT: slower.
- The pass's glue in C (`wbc/src/wbc_pass.c`, `tools.cores.wbc`, the arrays laid
  once and pointed to): the robot's drives told (`motion.drives`), the robot's
  world's torques, pairs and meters (`World.advance`, `drawn`), the robot's
  IMU, encoders, soles and skin read (`edge.felt`, `edge.read`: a contact's
  force the rows of `efc_force`), the robot's drives' heat (`heat.Heat`) -
  numpy's arithmetic operation for operation, numpy's clip and pairwise sum: the
  trajectory the same bit for bit, 1 530 -> 1 260 us a pass, 0.65 -> 0.79. The C
  wrench step's ctypes edge 180 -> 60 us (laid buffers, no np.cross); as the
  default, 0.83, the C step sat the chair 0 of 3 wobbles (bore 0.35 s of 1),
  fell in snow 3 of 3, hopped 0.85 m/s where 0.9 and fell turning at 0.69 m/s:
  the python step stays. libm here gives numpy's bits for sin, cos, tan, exp,
  log, atan2, sqrt, acos, asin, hypot and pow, tanh an ulp off.
- The robot's ask in C (`wbc/src/wbc_imp.c`, `wbc_stride.c`,
  `tools.cores.motion`): `impedance.ask` with modal's reading, poise, stride and
  leap.standing under the ask, numpy's orders in `wbc/inc/wbc_np.h` - (3,3)@(3,)
  and (2,3)@(3,) dgemv_t's tail contracted, fma(a2, x2, fma(a0, x0, a1 x1)),
  (2,2)@(2,) fma(a0, x0, a1 x1), dgemm's fma chain, a vector @ a stack and a 1-d
  dot a plain sum, einsum 'nia,ia->n' SSE's two lanes (20 000 draws each). 47
  880 asks over 14 scenarios, still in half of them, the same bit for bit; 1
  280 -> 8 us an ask; the robot's pass 1 130 -> 785 us, 0.88 -> 1.27 of real
  time, the trajectory's sha1 the python's. The law core's own C ask
  (`tools.cores`), as fast, left the python's bits from 0.5 s on: cut. The
  robot's latent step and the upper body's coupling on numpy's own OpenBLAS
  (`wbc_law.c`, `wbc_blas.c`: numpy's matmul dispatch - gemm, syrk, gemv, ddot
  or numpy's own loop by shapes and strides - and numpy's linalg dgesv on
  Fortran copies, 4 000 random shapes the same): 41 022 steps and 41 011
  couplings bit for bit. Bit for bit where numpy is the C's
  (`tools.cores.motion.exact_host`:
  numpy's orders and libm, here UCRT's - whose pow(x, 2) is not x x in 1 of 2
  000, numpy's for a scalar's square, numpy's x x an array's); CI's runners
  parted 3 asks of 9 463 on one - gcc's sincos for a sin and cos of one angle,
  glibc's own path at 0.855 < |x| < 2.43, built apart since -, 3 709 of 9 668 on
  another, whose numpy kernels are the runner's own: within 1e-9. The robot's
  whole-body step too (`wbc_step.c`, `wbc_rounds.c`, the generated core's rounds
  cut): numpy's a[:, idx] is F-ordered, the .T C - `J6[:, act].T @ w` is
  dgemv_t, a sum's other order -, and the robot's mass is read at each solve,
  the wear moving the mass on finding a load; every solve of 12 scenarios bit
  for bit, the robot's pass 825 -> 645 us, 1.55 of real time. Left in the pass:
  the robot's sensing, the wear's window 0.23 s every 4 s - the wear feeds the
  law (`wear.loaded`).
- The robot's pace against real time, this laptop, nothing else running:
  MuJoCo's step alone 74 us standing (nv 46, 17 contacts), 13.6 of real time;
  the robot's loop (`sprung.passed`) 727 us a pass, 1.38, walking 690 and 1.45;
  the page's worker 731, 1.37, the wear 3 %. Of a pass MuJoCo 91 us, the robot's
  ask and sensing 391, the drives' pass 162 - the surety field in python 155 us
  a call, four calls in three passes -, the world's glue 19, the drives told
  over the SIL buses 36. The field in C (`wbc_surety.c`, `tools.cores.surety`:
  CPython's vector_norm for math.hypot, C's for numpy's; pow for a scalar's
  square, x x for an array's), bit for bit at every call of the robot's law over
  12 s of the walk (test_compiled): the drives' pass 162 -> 20 us. The
  whole-body step's pointed write taken with M rescaled - `dict(s, M=M)` had
  sent 28 arrays through ascontiguousarray a solve -: 579 us a pass, 1.73,
  walking 520 and 1.92; the worker 535, 1.87. The robot's walk's smoke the same
  to the digit. MuJoCo's own timers over the robot's walk: a step 88 us - the
  constraint solver 40, collision 15 over 74 geoms, the rest kinematics, inertia
  and make. The robot's drives told over the SIL buses 24 us a call, the C's
  five frames 19 of a call. The suites run the robot flat out (`worker.session`,
  `sprung.laid`); real time is `worker.run`'s, the page's. The page's tier by
  the machine (`modes.TIERS`, said at boot; the BUSES box's row, the robot's
  headroom from `apart.paced`'s time stepped against the wall's): on 16 cores
  the robot's 27 boards in-process; native would take 3.0 and fit once the
  robot's body is wired to native; Renode 113.
- The robot's touch filter in C (`wbc_touch.c`, `tools.cores.touch`; the
  filter's memory one array, `touch.laid`, where seven keys of `g` were): bit
  for bit at 4 001 passes of the robot's law over 12 s of the walk, 120 -> 9.5
  us a call; the soles' arithmetic (`touch.soles`) the C's own, the python's
  beside the C in the test. The robot's loop 579 -> 440 us a pass, 1.73 -> 2.27
  of real time, walking 2.28; the worker 487, 2.05. The walk's smoke the same to
  the digit.
- The robot's twist step in C (`wbc_twist.c`, `tools.cores.twist`: the floor
  underfoot, the heading, the rhythm flipped, the gait modulated, the look; the
  step's memory one array, the words with `g` another, `se2.twist_laid`,
  `words_laid`): bit for bit at 4 001 passes over 12 s of the robot's walk once
  the floor's point took numpy's order for a fancy-indexed matrix, F-ordered,
  the (2, 2) @ (2,) fma; 118 -> 8.7 us a call. The robot's loop 440 -> 399 us a
  pass, 2.51 of real time, walking 2.50; the worker 455, 2.20; MuJoCo's step 85
  of the 399.
- The waits of the robot's table in C (`wbc_wait.c`, `tools.cores.wait`: the
  rows that halt the rhythm and the rows that raise the robot, held a pass; the
  table given at each call, 512 rows at most): bit for bit at 8 002 calls over
  12 s of the walk, 60 -> 7.2 us a call. The robot's loop 399 -> 368 us a pass,
  2.72 of real time, walking 2.69; the worker 418, 2.39; MuJoCo's step 84 of
  the 368.
- The robot's surety brace on the solve in C (`wbc_brace.c`,
  `tools.cores.brace`: the four dofs' inertia scaled off the solve's M, the
  tuck's torques and the cervical blend over the solve's answer, the drives'
  inertia, the legs' stiffness; the brace's matmuls numpy's own BLAS on the
  gathered submatrices in numpy's memory order, `M[rows, :][:, rows]`
  F-ordered): bit for bit at 4 001 passes over 12 s of the robot's walk, 96 ->
  14.6 us a blend. The robot's loop 368 -> 329 us a pass, 3.04 of real time,
  walking 3.02; the worker 381, 2.62; MuJoCo's step 82 of the 329. The hand
  ports' tests a suite of their own, test_ported.
- The rows that wake the robot's rhythm in the waits' C (`wbc_wait_woken`,
  `waits.woken_rows`: the last numpy of the latent step; the rows' python the
  reference in `machine.law.waits`, the waits split off `motion`): bit for bit
  at 4 001 calls over 12 s of the walk, 36 -> 6.0 us a call. The robot's loop
  329 -> 325 us a pass, 3.08 of real time, walking 3.02; the worker 382, 2.62;
  MuJoCo's step 84 of the 325.
- The copper's heat metered in the world's motor step in C (`wbc_pass_motor`,
  numpy's ddot), bit for bit over 12 001 steps; the drive frames' and the
  solve's pointers read off their arrays (`tools.cores.wbc.address`) where
  `.ctypes` built an object a call. The robot's loop 327 -> 311 us a pass, 5.0
  %: two trees interleaved, each run's fastest 1 500 passes - another session's
  bursts doubled a whole run's own.
- The page worker's referee and averages in C (`wbc_pass_paired` on MuJoCo's
  own contact array, `wbc_pass_averaged`), their numpy's at every pass of a
  walk and a shove that throws the robot (test_gynoid): a fall's test 7.2 -> 2.6
  us, the averages 4.8 -> 1.4 us, 8 us of a worker pass's 380.
- CPython 3.14's experimental JIT (`PYTHON_JIT=1`, in this host's 3.14.7): the
  robot's loop 307 -> 319 us a pass, 4 % slower over three runs each
  interleaved; the JIT stays off.
- The lodge's still boxes laid once off the model's own kinematics
  (`boxed.props`, `_laid_props`: a box welded to the world, the door read each
  call): 269 -> 25 us a call, identical at each of 1 556 calls of the page's
  worker walking; the robot's map refreshes about 120 times a second on the
  page.
- The robot's shield's QP built only when a row is short (`schema._evaded`): the
  same values where the QP runs, a short row on 2 of 13 334 law passes walking
  and 19 in the page's worker; `shielded` 307 -> 244 us a call, ~21 us of a
  world pass. Held at every call of the robot's walk, the worker, a chair, the
  doorway and the closing scene.
- The robot's map's refresh cut (`registry.seen`, `_boxes`, `boxes`): the match
  metric laid once a look, the box stacks at once; the page's worker 968 ->
  904 us a pass, 1.04 -> 1.12 of real time, two trees interleaved. Every call
  of the worker and the robot's bare walk and 4 x 48 000 fuzzed calls the same.
- `bodied`'s glue taken in one generated call a part (the part's leaves and
  pins, the robot's body constants; the leaves seen last call skipped in C)
  measured nothing on the robot's loop, +0.7 % wall: the 65 us a pass a loaded
  profile gave `fits` is not there unloaded; not kept.
- The robot's invariant EKF compiled from numpy (`inekf.points` on the robot's
  body, `inekf.step` on the filter's state, laid in g): the robot's loop 773 ->
  693 us a pass, 1.32 -> 1.45 of real time, two trees interleaved. The filter's
  whole state the same at each of 26 336 law passes of the played walk, turns,
  moves and strafes, the chair and the bed, both parts held.
- The robot's capture point's barrier compiled, a ring's length a part
  (`barrier.ringed` through `bodied.on_shapes`, the hull on Python's floats):
  the loop 681 -> 648 us a pass, 1.48 -> 1.54 of real time. The robot's run the
  same at each law pass of the chair's sit and rise, the bed, the hop down and
  the played walk.
- The robot's DC link step compiled from numpy at every world step
  (`dclink.compiled`, `stepped`), the field's seek (`field.seek`, the table's
  scan `due` apart) and bemf's constants laid as arrays: the robot's loop 701 ->
  671 us a pass, 1.44 -> 1.49 of real time, two trees interleaved. The robot's
  run the same at each law pass of the chair, the bed, the hop down and the
  walk; the walk's smoke the same to the digit.
- What bears the robot weighed and the forefeet compiled from numpy
  (`observer.weighed`, `forefoot` on the sense's feet: the observer's own
  `mj_kinematics` a law pass gone), the points' masks and the edge's pointers
  laid once: the robot's loop 610 -> 589 us a pass, 1.63 -> 1.70 of real time.
  The robot's run, the observer's forces and the invariant EKF's whole state the
  same at each of 20 335 law passes of the played walk and turns, the chair, the
  bed and the hop down.
- The clearances of the robot's shield compiled from numpy (`capsules.felt` on
  the shield's own data, `capsules.Own`: posed, every pair's nearest points and
  clearance Jacobian, shapes fixed; `shielded` takes the near rows), the tracer
  an einsum on a constant operand, the order read on draws where the einsum's
  result fits more than one: the robot's loop 594 -> 539 us a pass, 1.70 -> 1.88
  of real time. The robot's run and every pair's clearance the same at each law
  pass of the five scenes. The brace's python beside the C
  (`machine.law.brace`), motion at the cap.
- A plan that finds no way through a door square on opens the cells the robot could
  turn its chest through, and asks of each how narrow it is over eight ways:
  24 800 gaps, one at a time 3.8 s of the planner's process, and the robot's loop
  stood for its answer. All at once in C 19 ms, the same bits (`narrowed`).
- The gap of the robot's wayfinder compiled from numpy a room's size a part
  (`wayfinder.gap` on every box, those out of the band masked, the same as
  compacting them in 100 000 fuzzed rooms): the robot's loop 527 -> 502 us a
  pass, 1.90 -> 2.02 of real time - the walk's room empty, the gap 100 us of
  numpy on nothing. The tracer's reduction of none the start alone (a min from
  the initial had read past the empty source), one from an initial of the
  robot's state or one numpy refuses Untraced. The robot's errands through the
  lodge (the door's gauge on, the chair, the bed), the five scenes and 14 001
  gaps beside numpy the same.
- The robot's state told to the page at 60 Hz pickled 866 us, the room's 53
  props taking 820: tuples of numpy scalars, each pickled through numpy's
  reconstructor. The props' boxes in Python floats (`boxed.props`,
  `boxed._box_of`, `.tolist()`, the same values): the pickle 54 us, 24 -> 16 kB,
  told 403 -> 294 us; the page's worker with the robot's state told and pickled
  722 -> 658 us a pass, 1.39 -> 1.54 of real time. The robot's run in the five
  scenes and the errands through the lodge the same.
- MuJoCo's step 84 us walking, 11.9 of real time alone, 102 in the lodge;
  nothing in MuJoCo's options unused (no sensors, no energy; the Newton solve at
  1e-8 on elliptic cones the robot's physics). From fc3996cb, two trees
  interleaved: the robot's loop 634 -> 497 us a pass, 1.59 -> 2.02 of real time;
  the page's worker, the state told and pickled, 859 -> 646, 1.18 -> 1.56. A
  pass without the robot's law 176 us: MuJoCo 79, the pass's C 30, the Python
  round both 66. The surety weights of the robot's ask compiled (two parts, the
  same bits) measured nothing: not kept. The step's ctypes edge 66 -> 53 us a
  solve (np.broadcast_to).
- The glue round the robot's compiled parts 77 us a pass walking, the parts' C
  alone 1.5-3 us a call, `fits` 45 of the glue - a loop walking each leaf's path
  1 us a leaf. Each build's checks and walk written out once
  (`tools.cores.glue`, beside the result's `maker`): the glue 66 us, the robot's
  loop 500 -> 492 us a pass (-3.1 % cpu), 2.06 of real time; the five scenes and
  the errands the same, every part held. What is left of the glue fresh
  arguments each call (`modal_sensed`'s loads a list, the robot's hips, arms and
  prop new arrays) and `sense`'s 40 views.
- The lodge's lamp switch 15 us a world step in python: the switch's geom
  against a hand's now paired in C on MuJoCo's contacts (`wbc_pass_paired`, the
  referee's), the same pair at each of the lodge's 17 424 geom pairs; the page's
  worker 657 -> 644 us a pass, the robot's errands through the lodge the same.
  numpy's float64 tanh (SVML's, X86_V3 here) transcribed with fma, the 16
  intervals' table, matches np.tanh at 2.1 million values - the C runtime's
  parts at 20 %: a C twin of the robot's gearboxes may use the tanh.
- The pass of the robot's walk across the history (the fastest 1 500 passes by
  process time, a worktree a commit): 312 us before the kernel's steps; the
  momentum observer in python +240 (in C +42), the capture point's barrier +62,
  the DC link +21, the right-invariant EKF +125, the body schema's 18 capsules
  +136, the shield on the room and the wayfinder +104, the noisy buses +21 - 896
  at the steps' end, 531 with the DC link and the ischia compiled, 573-646
  since: one commit's runs 10 % apart under the other sessions' load. In a pass
  (the robot's parts wrapped after laying): the law 367 us of 670, the sensing
  83, the shield 41 - a solve on the mass matrix, 12 of 13 pairs near walking -,
  the C step 37; the compiled parts' wrappers 60 us a law pass of their 113,
  timed bare - a timer at each stage had read 295. Cut, the trajectory's sha1
  the same over the walk, the lie and a chair: the pelvis's pitch alone where
  the law took the whole of `modal.trunk_turns` for the pitch (43.5 -> 12.1 us),
  `np.isin` of two constants (13.8 us) and the hips' indices laid once, the
  arms' modes an array, the drives' clip in place, the touch's Jacobians laid on
  the body, the IMU's sums one array (`inekf.IMU`): the pass 573 -> 510 us,
  -10.9 %, the walk's smoke the same.
- Since: the drives' pass in one C call (6623b4ee: 25.2 -> 10.2 us), the 1 kHz
  pass beside the law in one C call (eeacae40: 59 -> 38 us), the pass's small
  calls told once (e5d7ff19), the loop on a cache apart (f8e0756f); `borne.read`
  in C (e6966624). Left: `modal.given` 30 us, the ask's ~120 us of statements
  between the compiled parts.
- The robot's loop's remaining Python glue moved into the `_quick` C-API
  extension (`tools/cores/quick_law.c`, `quick_loop.c`, `quick_glue.c`,
  bound by `tools.cores.quick_law` / `quick_glue`) and `wbh_world_advance`
  (`wbc/src/wbc_world.c`, `wbc/test/harness_world.c`): the MuJoCo substep
  loop (`steps.advanced`), `modal.given`, `schema.shielded`,
  `emancipation.held` (including `observer.bearing` scan),
  `observer._beside_fill`, `motion.drives`, `motion._told`, seat-corner
  force sum, `worker.stepped` post-step (`paired` + `averaged` + `drawn`),
  `edge.held` (`wbh_sil_stalest`), `field.due`, `se2.step_physical_twist`,
  `touch.step`, `waits.backs`, `motion.surety`, `emancipation.step`,
  `emancipation.opened`, and `somatic.asked` run in C, while `inekf_points`
  and non-seated `borne` overlap with `wbc_gmo_step` inside
  `observer.beside` (`obs:behind` wait 61.6 -> 5.9 us/law). On the
  32-core host (`pace.py`): full walk (every step in - camera, stereo,
  vision, room, planner, wear) 382 -> 330 us/pass (worst 403 -> 353 us,
  x2.48/x2.62 -> x2.83/x3.03); blind walk x2.64/x2.81 -> x3.02/x3.23
  (`passes e52baaf0fef901a2`, `qpos 1668b4d6213c`), blind bed
  x1.70/x2.51 -> x1.84/x2.73 (`passes 7f0e295581fa56d3`,
  `qpos 71754163dc0c`), blind chair x2.18/x2.63 -> x2.39/x2.96
  (`passes 770e81f93e8c349b`, `qpos c2c86e9ee61e`); bare `sprung.passed`
  261.5 us/pass (x3.82), bare `worker.stepped` 299.0 us/pass (x3.34),
  Python glue ~8.8-9.0 % of a pass, and `test_tick` verifies every law
  pass bit for bit against the pure-Python twins across walk, told-rest
  and bed lie.
- A host of one cache for all its cores (this laptop): the robot's helpers were
  placed off the loop's first core alone, and the core they share was the one
  the world's stage - `mj_step1` beside the law (harness_world.c) - is held to.
  The vision spins there between its looks, so a stage waited for stood behind
  it for a time slice, 14 ms, in 15 passes of 100: standing x0.57, the chair's
  errand x0.53 or x2.4 by which came first. Off the loop's three cores
  (`core_masks.LOOP_CORES`) x3.6 standing, the chair x2.1, the bed x2.1, the
  walk x2.7, every pass the same bit for bit. The body of 23 drives walks at
  x2.7 where the one of 21 did at x2.9.
