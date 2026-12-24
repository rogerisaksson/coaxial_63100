# Findings: identification

The robot's body identified of what a robot of the same build measures
(`machine.identify.sysid`, `tests/test_sysid.py`, `tools/sim/sysid.py`): the
drives' torques are linear in each link's ten inertial parameters and each
drive's armature, viscous and Coulomb friction, tau = Y(q, v, a) theta; Y is
Newton-Euler down the robot's tree from the pelvis's IMU and the encoders, only
the drives' rows measured. The same arrays come off MuJoCo and off a robot on a
stand, the boards' currents the torques. What the robot's law senses:
[sensing](sensing.md); the drives: [drives](drives.md).

## The regressor

- The robot's drives' rows against MuJoCo's inverse dynamics at 40 random
  states, the pelvis anywhere, the loose dofs moving: 5e-14 N m apart of 8. The
  pelvis's frame set still, the specific force the base acceleration: gravity
  rides in the IMU's reading and nowhere else.
- 30 links, 35 hinges, 23 drives: 369 columns. The pelvis's own ten are zero in
  every drive's row; the hair's and hems', unsensed and at rest in the law's
  model, fold into the head's and shanks'.
- A joint's axes and anchors are MuJoCo's per joint (`xaxis`, `xanchor`), not
  per dof.

## The campaign

- On the stand (`mjcf.STAND`: the robot's pelvis welded 1.3 m up, `solref`
  0.005): every drive swung at once brought limb onto limb - feet on feet 417
  steps of 12 000, forearm on thigh 372, shank on thigh 290. A limb at a time
  (`campaign.STAGES`), the limb's joints swung 35 % of their range 5 % from
  either stop and the unlimited 0.5 rad, the hip's roll abducted, the robot's
  arms held out in front (`campaign.POSE`, shoulders flexed 90 deg): 0 steps
  touched in 24 s.
- The shoulders' rolls swung so too, 17 to 44 deg, rolled a hand bent up from
  its arm in to the head: 49 to 163 steps touching in 4 campaigns of 13. Swung
  11 deg about 12 in (`campaign.NARROWED`), 0 in 9. An ankle's rotor is read
  inside its play or left at its armature, 14 % off, by the phases drawn: with
  seed 1 on the new body, with seed 2 before it.
- MuJoCo's `frictionloss` is Coulomb past 0.25 rad/s and a dead band below: read
  everywhere, a drive's viscous friction came out 0.7-2.1 N m s/rad for 0.3 and
  the Coulomb 0.1-0.4 for 1.2-2.2. A drive's row read only where the drive
  slides faster than `STICK` 0.25 rad/s: Coulomb within 0.5-5 % on the arms, the
  trunk, the knees and the ankles, viscous within 0.02, a knee's armature
  0.162-0.182 for 0.177, an ankle's 0.292-0.304 for 0.293; residual 0.06-0.9 N m
  rms a drive.
- A limb's stage of 4 s holds no period of the 0.23 Hz tone: a hip's Coulomb
  friction came out 5-22 % off by the phases drawn, two seeds. At 8 s a limb (48
  s) the hips' 9-10 % and a hip yaw's 13-14 % at either seed, viscous within
  0.16 N m s/rad, the residual under 1 N m: the suite's campaign, the rows read
  at 50 Hz.
- The base parameters are the campaign's own: laid from random states with the
  pelvis free, masses stood apart from first moments that on the stand, the
  pelvis still, never do - their fits 1e14 with their doubt. Found in the
  campaign's regressor by pivoted Gram-Schmidt, a column kept at 1 % clear, one
  under 1e-9 of the largest dropped as rounding: 237 of 343, condition 1e-3; 92
  trusted (under 10 % of themselves), 48 within 5 % of the model's, 65
  within 20. The pivot's ties - every scaled column starts at 1, the masses
  alike in the insoles' rows - fell to rounding: `pelvis.m` left the base on a
  1e-13 change of the rows. The first of a tie is taken (`sysid.TIE`), a sum
  landing on the parent.
- Untold on the stand: a hip's yaw armature (the swing 8.75 deg within the
  stops: 3.5-4.8 for 0.177) and the roll's (swung with the whole leg about the
  roll axis: 1.0-2.6 for 0.49); a foot's and the toes' tensors, the toes' sprung
  hinge barely moving, split between the two (hz -0.71 and 0.74 for 0.02 and
  0.002, the sum right).
- 0.5 kg in the robot's left hand: the forearm's first moment -0.031 -> -0.156
  kg m, read -0.155; the upper arm's -0.271 -> -0.411, read -0.412; the trunk's
  3.585 -> 3.756, read 3.751.
- Hung in a harness (`World.hang`) where the stand would hold the robot, a
  robot's rig: the pelvis 79 mm down on the harness, bouncing at 1.8 Hz under
  the limbs; 48 s, 0 steps touched, residual 0.24 N m rms a drive (the stand's
  0.28), 110 base parameters trusted (101), 70 within 10 % (69). 237 base
  parameters either way: the bounce tells no mass from the first moment at the
  base's 1 %. A load cell in the harness (`World.pull`, `sysid.hung`: the cell's
  force on the robot and moment about the pelvis's origin, six rows beside the
  drives') adds the pelvis's ten: 247 base parameters, 115 trusted, 83 within 10
  %, the robot's mass 31.142 for 31.143 kg; the force rows' residual 0.07 N m at
  the 0.1 m lever, the moment rows' 0.3-0.57.

## The corrections

- `identified.correction` moves the robot's build the least that fits the
  campaign: each link's mass and first moment and each drive's armature and
  friction, least squares with a ridge (0.3 of the regressor's mean column) on
  each move in the kind's unit (0.1 kg, 0.02 kg m, 0.01 kg m^2, 0.05 N m s/rad,
  0.1 N m); a link's inertia about the centre as built, the inertia about the
  origin following the mass and centre, so every link stays a body; no mass
  under a quarter of the build's, no drive parameter under none.
  `identified.save` writes the correction
  (`machine/humanoids/<robot>.identified.toml`, `identified.IDENTIFIED`);
  `wbc.Body` lays the correction over the robot's law's model whole, so the C
  arrays (`tools/cores/model.py`) follow.
- A base parameter is a sum over neighbouring links: laid on one column
  apiece the links' own tensors were no body's (the trunk's principal
  moments 0.044, 0.078, 0.178; a hip roll's -896); laid in part, a hip's
  residual rose 6.5 N m. Priced of each parameter's own size the hand's
  0.5 kg cost 14 units and landed as the trunk's mass and the arms' first
  moments, the other arm's residual up 0.31 N m.
- The 0.5 kg in the robot's hand, on a third campaign: the hand and fingers 0.19
  and 0.22 kg heavier (their columns one, the gripper held), the forearm 0.06;
  the shoulder's residual 3.37 -> 0.05 N m, the elbow's 1.93 -> 0.05, the
  trunk's 1.5-4.5 -> 0.1; no other drive's up by more than 0.06.
- A world built 15 % off the figure, every link's mass, centre and inertia
  and every drive's armature and friction drawn apart: Coulomb read back
  within 0.6 % at the median, 10.4 % at worst; a knee's and an ankle's
  armature within a few %, viscous 11.5 % at the median (0.3 N m s/rad is
  little torque); 107 base parameters trusted, 61 within 10 % of the world's.
  The correction laid over the build: a fresh campaign's residual 0.60 ->
  0.36 N m rms a drive, the world's own model 0.30 (the friction band, the
  hems); the trunk's rows 1.19 and 2.9 -> 0.28 and 0.18.
- Constrained centred link inertia tensors (`identified._project_inertia`,
  `identified.links_of`, `identified.shares`): every link's centred inertia is
  fitted alongside `(m, h)` and `(J, b, f)` in the shared inertia unit
  (`j_u = 0.01 kg m^2`, ridge scaled on the base columns so adding 168 tensor
  columns does not soften base regularization), projected onto the convex
  rigid-body cone (`mass >= KEPT * m0`, `eig_min >= KEPT * eig0[0]`, triangle
  margin `eig[0] + eig[1] - eig[2] >= KEPT * (eig0[0] + eig0[1] - eig0[2])`),
  cross-validated as a held-out group apart against the residual remaining after
  the held-out base move, and reconstructed with exact parallel-axis shift.
  `identified.correct` enforces the full triangle inequalities
  (`eig[0] + eig[1] > eig[2]`) and refuses unphysical tensors. On the world 15 %
  off the figure, held-out stand misfit falls 0.494 -> 0.208 N m (world 0.111)
  and walk misfit falls 0.424 -> 0.319 N m (world 0.283, 0.75 of the way, worst
  drive rise +0.01 N m); with `torso` and thigh centred inertias scaled
  1.4-1.6x, all three move toward truth while held-out misfit falls 0.192 ->
  0.145 N m (world 0.110, worst drive rise +0.062 N m) and every link remains
  strictly realizable. Earlier naive attempt (not kept): freeing tensors without
  separate held-out shares degraded stand misfit 0.45 -> 0.51 N m rms a drive.
- The world with gearboxes (`physics.BOXED`): the rotors ring at their mode (187
  rad/s at a knee) through the campaign, in the motor's encoder and the torque
  that drives the motor; the armature read off the encoder's second differences
  came out negative on 7 drives and the links' residual 0.3-2.8 N m. The arrays
  low-passed both ways at 10 Hz (`campaign.smoothed`): residual 0.05-0.42, every
  armature positive, the hips' within 3 %, the rest 3-46 % off.
- Two of the world's own under the negative armatures: the box's wind-up
  integrated against the link's start-of-step speed where MuJoCo moves the link
  at the end's - dt qd on every wind-up, 2 mrad of a 4.4 mrad play at 2 rad/s,
  and the link's jerk on the rotor's second difference -, and the box's damping
  and mesh against that stale speed, (c + mesh / 0.02) dt qdd, 0.13 kg m^2 at
  the waist. Gone (`Boxes.moved`, the step's middle's speed): the gearbox's
  play test crosses in 89 ms where 142.
- The rotor's inertia on the steps inside the play, where the box passes
  nothing: the motor angle's second difference is the torque's mean over the two
  steps about the sample, over J (`campaign.boxes`): within 1.2 % on all 21
  drives. Each box with that rotor: the wind-up within 7 % and the play within 1
  % on 17 drives, the knees' and elbows' wind-up 5-13 %, the ankles' 28-35 % low
  and their play 12 % (their rotors ring across the play, the lowest mode, 93
  rad/s); the damping 10-40 % low. The mesh's friction is not read: the friction
  acts through the rounding's slope, mesh / 0.02 rad/s, 5 times the damping, and
  the ring swings the sliding across the rounding within a step. Not kept: the
  mesh from the steps sliding past 0.04 rad/s - within 10 % at the hips and the
  neck, 60-70 % off at the knees, nothing at the arms; the rotor's inertia
  fitted with the box on the wound rows - the fit wandering, choosing the rows
  anew; the box read on arrays low-passed at 3-20 Hz, every wind-up 20-90 % low:
  the wind-up's signal is the ring's size.

## On the robot's walk

- The robot's walk on the gym's world 15 % off the figure, 0.69 m/s for 9 s, the
  robot's edge arrays and the drives' torques a step: a row is read where the
  model holds (`sysid.free`) - no joint of the limb within 2 deg of a stop,
  nothing touching the limb's skin from the sample before to the one after.
  Against the world's own model the trunk's rows read 0.02-0.03 N m rms, a hip's
  1.3-2.3 and a knee's 0.9-1.2: the edge's differences (the same rows off the
  world's own state 0.3), a swinging hip's row 0 within the swing and 2-6 N m
  the sample the sole landed, before the guard. The arms' rows fall to the
  elbow's stop, 2.7 deg flexed.
- Judged on the walk's second half, N m rms a drive in the mean: the build 0.53,
  the world's own 0.35; corrected on the stand's campaign alone 0.62 - the
  robot's hips' and knees' 1.8 and 1.3 -> 3.1 and 2.4: the pelvis still on the
  stand, masses and first moments never stand apart -; on the walk's first half
  alone 0.44; on both 0.42, the trunk's 0.47, 0.45, 0.11 -> 0.30, 0.17, 0.03, no
  drive's up by more than 0.02 (`test_the_robots_model_holds_on_its_walk`).
- Of what the world's own model takes off the build, the correction on both
  takes 0.57 (build 0.613, corrected 0.511, world 0.433) and on CI's Linux
  0.62 (0.872, 0.782, 0.726): of the build's whole 17 and 10 %. The
  platform's arithmetic moves the floor no model takes, not the share.

## Standing on the robot's insoles

- The six rows of the robot's pelvis (`sysid.regressor`'s last: the force on the
  robot, world, and the moment about the pelvis's origin in the pelvis's frame)
  are MuJoCo's inverse dynamics to 3e-13 N m at 20 random states. Standing on
  the robot's law and swaying (#202) 8 s, the insoles' pressures along the
  soles' normals at the centres of pressure against the rows, shear-free about
  the point under the pelvis at the insoles' height (`sysid.borne`): the robot's
  weight 305.2 for 305.5 N, 0.034 N m rms apart at a 0.1 m lever, the moments
  0.13 and 0.45 N m rms apart on swings of 2 and 18.
- Those three rows beside the stand's campaign add the pelvis's own to the base
  parameters, 237 -> 239: the robot's mass 31.14 kg to 0.02 %, and a first
  moment of the pelvis (hz -0.137 for -0.147 kg m, 6 % off), which the drives'
  rows never show.

## On-line, under a load

`machine.identify.wear` (tests/test_wear.py): the rows of the robot's walk every
4 s against the build's prediction, where the model holds; a load in a hand (a
mass and first moment), each drive's Coulomb and viscous friction and torque an
amp the movers, a Kalman filter on a random walk keeping each with a doubt, each
drive's rows weighed by the drive's misfit the window before; the robot's boxes
by `campaign.boxes` on the window; the bands, a load's most and the service
interval the build's [service]; an alarm a drift past the band by two doubts.

- Walking at 0.69 m/s with the robot's jeans on (`mjcf.HEM_KG` 0.12 kg), 0.5 kg
  put in the left hand reads 0.48 +- 0.2 kg there within 12 s, 0.00 in the
  right, no alarm, and is laid into the law (`wear.loaded`, the law body's `m`
  and `g['fr']`) and shown in the page's `SERVICE` box; the left knee's friction
  doubled reads +0.98 N m for +1.2, the left hip's torque an amp 0.8 reads -0.23
  relative, and the right elbow's encoder zero slipped +20 mrad reads +20.0
  mrad, each named within 14 s; a window 0.3 s. Standing on the robot's insoles
  (`#202`) with 1.5 kg on the back (`torso`), `wear.torso_load` reads 1.500 kg
  off the insoles' rows (`sysid.borne`) and lays the load into the robot's law.
- A kt's column whole - the drive's predicted torque - told nothing from the
  friction's columns (the knee's doubling read as kt +0.25); short of the
  friction the column does.
- The jeans' hems swinging on the robot's shanks, at rest in the law's model,
  read the knees' torque an amp 12-21 % high and their friction 0.5-0.8 N m low
  as built, a false alarm at 0.15. Integrated in `wear._hemming` as 2-DoF
  pendulums with their stops (`jnt_solref`, `jnt_solimp`) at the world's step
  from the pelvis's IMU and the legs' encoders, and the samples within 5 steps
  of a hem stop masked out, the robot's 10 s walk as built raises no alarm and
  keeps every drive's residual under 0.25 N m. Not kept: the hems swung in the
  law's model from the robot's motion by the law's inverse dynamics - free,
  three times the world's, which bang on their stops; held at their stops, the
  stops' impulses in the rows read the hips 1-2.5 N m off.
- The robot's rows recorded a step early (the edge read at a pass's start after
  the pass) misfit the hips 4-6 N m rms for 1.5-3.
- A window's edge rows, their neighbour beyond the window unseen: kept on their
  own clear, a sole's landing read the right hip's friction -1.4 N m and the
  right knee's torque an amp +0.67 relative in 36 s, both named; wrapped round
  (`np.roll`), the edge rows had been judged by the window's other end. A
  neighbour unseen counts as touched (`sysid.free`).
- The robot's regressor in C, compiled from numpy
  (`machine/identify/regressor.py`, `tools.cores.held`): numpy's arithmetic
  operation for operation - 'nij,nj->ni' on R's views SSE's two lanes, the other
  einsums a plain sum, the cross's formula, each read off numpy's own -; 0 of
  5.35 M entries apart over three windows of the robot's walk, 9 against 57 ms a
  window, the wear's worst pass 202 -> 116 ms. The regressor's port by hand ran
  9.4 ms at 400 states, the build 5.95 at -O3 (8.0 at -O2), each level bit for
  bit.
- The window of the robot's wear a part a pass (`wear.wearing`,
  `worker.stepped`): the hems, the rows and the insoles' a hundred states a
  part, the movers' columns, the filter, the boxes, the load laid last - the
  arithmetic of one pass; the worst pass walking 118-146 -> 18.2 ms over three
  windows, the trajectory and the wear the same to the bit, the load laid and
  the page's report 19 passes later.
- Wear alarms off a seat and a fall (`machine.process.worker`,
  `machine.identify.sysid`, `machine.identify.wear`, `machine.identify.campaign`,
  `tests/test_wear.py`): earlier, sitting on the lodge's chair named `waist.kt`
  4.3 s in and sliding off named `spine`/`spine_roll`/`waist`, while under
  compliant gearboxes (`physics.BOXED = 1`) 1 ms thigh-to-chair impacts
  (146.4 N, -32.08 N m) aliased past 200 Hz `edge.contacted` into unmasked 1 kHz
  samples (`left_hip.f +8.60 N m`, `left_hip_yaw.f +7.76 N m`), sparse 1-2 row
  windows broke Huber median scale, missing output-side servo armature in
  `sysid.stepped`/`_state` biased `right_knee.kt` by -29 %, and backlash-wall
  impacts in `campaign.boxes` underestimated `spine_roll`/`waist` stiffness by
  31-38 %. Sampling `edge.contacted` at 1 kHz before `steps.ahead_early`,
  smoothing compliant-gearbox windows at 10 Hz with a 3-tau contact guard and
  full stepped output armature, filtering drives under `MIN_ROWS` (6) rows in
  `wear.step`, and restricting `campaign.boxes` stiffness fits to pure 4-step
  engaged stencils (rejecting non-positive play) brings `test_sysid` gearbox
  wind-up error to 7.4 % worst (play 1.1 %) and raises 0 false alarms across all
  20 chair sit/rise, slide-off and 220 N shove-fall sweeps on both rigid and
  boxed worlds (`test_no_false_alarm_on_chair_sit_rise_and_shove_fall`).
- On CI's runner (the host workflow at 1ea2c323) test_sysid_live rose past the
  test's 0.4 N m at the right knee, +0.58; here the test held.

## On the robot's boards

A drive on the board, through the wire alone (`coaxial.control.identify`,
`tools/bench/sysid_drives.py`, tests/test_native_sysid.py): held as a stepper at
2 A, swung by the board's own loop (device 12, a Direct regulator on `theta`,
rows of 10 ms), the board's DAQ streaming two phase currents and the A1335 in
one stamped record at 100 Hz; the rotor frame's q current times kt the torque,
`sysid.motor` the least squares for J, b, f and the gravity on the shaft.

- The leg's four boards on `native://` (`humanoid_leg`, 36:1 joints), 16 s
  each, against the world's own J, b and m g arm / gear:

| drive | J kg m^2 | b N m s | gravity N m |
| --- | --- | --- | --- |
| hip | 2.37e-4 for 2.13e-4 | 1.35e-3 for 1.19e-3 | 0.339 for 0.327 |
| knee | 1.77e-4 for 1.59e-4 | 1.10e-3 for 1.03e-3 | 0.200 for 0.191 |
| ankle | 1.25e-4 for 1.24e-4 | 1.03e-3 for 0.88e-3 | 0.032 for 0.026 |
| foot | 1.09e-4 for 1.21e-4 | 1.05e-3 for 0.84e-3 | 0.0074 for 0.0065 |

- The torque left over 0.12 to 0.24 of the torque's rms; the Coulomb term
  under 1.5e-4 N m where the world has none. Seven campaigns on the hip read
  J 1.87 to 2.39e-4, b 1.35 to 1.42e-3, gravity 0.339 to 0.355.
- A record's mean current turns with the shaft: the A1335 is taken at the
  window's middle (half a window before the snapshot) and half the A1335's poll
  period later (the snapshot is the last poll, 0.23 ms old in the mean), the
  vector grown back by the sine over the turn; each tone at one speed, the
  first's swing 1.2 rad, the 2.9 Hz tone the inertia's (without that tone the
  hip's J read 1.65e-4). Half a window off, b read -6e-3; the poll left out, +20
  to +30 %.
- Not kept: the log ring (device 5, angle and drive at the link's share)
  overflows at this host's 12 ops a second to the native limb, the ring's
  records bursts; single-sweep records are the PWM's ripple, J 2e-5.
- A profile loaded whole on a native rig lays the profile's model on the world's
  plant, and the emulator clears the load's inertia and damping with a motor's j
  or b laid live: the hip's J read 1.2e-4, the bench flywheel rang at 30 Hz. The
  record takes the profile's drive part alone.
- The current vector's angle from two phases and the A1335 agree to 0.26 rad
  el rms on the hip's swing: the hold's lag, 0.3 rad el at 2.9 Hz, is what is
  read; the A1335's 12 bits are 0.088 deg.
- Full 21-board tree campaign on `native://` (`World.wire_native()`,
  `test_native_sysid.py`): 24 s stand excitation across all five extremity
  buses runs 504 000 CRC-16 Modbus RTU `0x6E` frames (0 comm errors, 0 faults,
  0 overruns, 0 steps touched, max NTC 28.3 C), identifying 258 base
  parameters (condition 7.15e-4, worst drive residual 0.86 N m, mean 0.141
  N m), Coulomb friction within 7.4 % across all 21 drives, viscous damping
  within 0.045 N m s/rad, identifiable knee/ankle/elbow armatures within
  0.9 %, and 109 of 136 trusted base parameters within 20 % (97 within 5 %);
  `identified.correction` lays back a strictly realizable body model. All 21
  rotors' armatures (including hip yaw and hip roll) are read within 1.2 %
  inside gearbox play by `campaign.boxes`.
