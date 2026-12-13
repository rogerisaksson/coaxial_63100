# Done

What left [TODO](TODO.md), the oldest first; a line's numbers are in the file
the line names. A closed item is cut from the list and gets a line here, last;
the two hundred and fifty before these: [DONE_1-50](DONE_1-50.md),
[DONE_51-100](DONE_51-100.md), [DONE_101-150](DONE_101-150.md),
[DONE_151-200](DONE_151-200.md), [DONE_201-250](DONE_201-250.md).

1. The crafts' laws compiled from their Python (`machine/aircraft/so3_pack.py`,
    `machine/aircraft/so3_step.py`, `machine/aircraft/wing_step.py`,
    `machine/aircraft/helicopter/step.py`,
    `machine/aircraft/ornithopter/step.py`,
    `machine/aircraft/aerobat/step_obs.py`, `machine/aircraft/aerobat/step.py`,
    `machine/aircraft/helicopter/law.py`, `machine/aircraft/ornithopter/law.py`,
    `machine/aircraft/aerobat/law.py`, `machine/aircraft/helicopter/kit.py`,
    `machine/aircraft/aerobat/observer.py`, `machine/aircraft/wingborne.py`,
    `aero/test/harness.c`, `tools/cores/aero.py`, `tests/test_compiled.py`):
    expressed the helicopter's, ornithopter's and aerobat's full `Core.step`
    laws as readable branchless numpy over `machine.libm` and compiled all
    three to C11 via `tools.cores.bodied.on_args` with per-variant cache tags,
    retiring `aero/test/harness_so3.c` and all 11 hand-ported `aeh_*` helpers
    from `aero/test/harness.c` and `tools/cores/aero.py`; all three match their
    numpy bit for bit (0/18 apart) and their scalar `Core.step_py` to rounding
    (`0.00e+00`, `6.94e-18`, `0.00e+00`; 35.6, 27.9 and 49.6 us/step;
    `test_compiled` 37/37, `test_aerobat` 11/11, `test_helicopter` 20/20,
    `test_aero_core` 30/30, `test_views_flying` 14/14, `test_quad` 26/26,
    `test_vectorized` 5/5, `test_platform` 55/55, `test_structure` 3 644/3 644).
2. Identification on the robot (`machine/identify/identified.py`,
    `machine/body/peripherals.py`, `tests/test_sysid_live.py`,
    `tests/test_native_sysid.py`, `tools/dev/touches_machine.py`,
    `docs/findings/identification.md`): enforced full 3D rigid-body
    realizability (`mass > 0`, `eig_min > 0` and triangle inequalities
    `eig[0] + eig[1] > eig[2]`) in `identified._links` and `identified.correct`;
    added convex rigid-body cone projection (`_project_inertia`), exact
    parallel-axis reconstruction (`_combine`) and separate Pass-2 held-out
    cross-validation shares for each link's centred inertia tensor (using the
    shared `kg m^2` inertia unit `j_u`), improving held-out off-figure stand
    misfit (`0.494 -> 0.208 N m`, world `0.111`) and walk misfit
    (`0.424 -> 0.319 N m`, world `0.283`, 0.75 of the way, worst rise
    `+0.01 N m`) while moving perturbed `torso`/thigh centred inertias toward
    truth (`0.192 -> 0.145 N m`, world `0.110`); added the end-to-end 21-board
    `native://` tree identification campaign across five extremity buses
    (`World.wire_native()`, 504 000 Modbus RTU frames, 0 comm errors, faults
    or overruns, Coulomb within 7.4 %, viscous within 0.045 N m s/rad,
    armatures within 0.9 %, 109/136 trusted base parameters within 20 %) and
    moved the physical COM4 bench drive item to `docs/todo/bench.md`
    (`test_sysid` 39/39, `test_sysid_live` 12/12, `test_native_sysid` 12/12,
    `test_wear` 14/14).
3. Wear alarms off a seat and a fall (`machine/process/worker.py`,
    `machine/senses/edge.py`, `machine/identify/sysid.py`,
    `machine/identify/wear.py`, `machine/identify/campaign.py`,
    `machine/body/peripherals.py`, `machine/body/peripherals_cfg.py`,
    `tests/test_wear.py`, `docs/findings/identification.md`): sampled contacts
    at 1 kHz via `edge.contacts_into` into a dedicated wear scratch buffer
    `_wear_y` on non-law passes before `steps.ahead_early` (leaving the law's
    `edge.contacted` stream untouched for `test_gate` 4/4) so 1 ms chair/floor
    impacts cannot alias past 200 Hz touch masking, added output-side servo
    armature to `sysid.stepped`/`_state` when compliant gearboxes are active
    (`physics.BOXED = 1`), smoothed boxed wear windows at 10 Hz with a 3-tau
    contact guard and a `MIN_ROWS` (6) per-drive row floor in `wear.step`, and
    restricted `campaign.boxes` stiffness fits to pure 4-step backlash-clear
    stencils (rejecting non-positive play); `test_sysid` gearbox wind-up error
    is 7.4 % worst (play 1.1 %) and all 20 chair sit/rise, slide-off and 220 N
    shove-fall sweeps (rigid and boxed) raise 0 false alarms (`test_wear`
    15/15).
4. The aerobat's aerodynamics from the form (`machine/aircraft/aerobat_form.py`,
    `machine/aircraft/aerobat/form.py`, `machine/aircraft/crafts.toml`,
    `machine/aircraft/polars.py`, `machine/aircraft/airframes.py`,
    `machine/aircraft/compile.py`, `machine/aircraft/airfield.py`,
    `machine/aircraft/aerobat/law.py`, `machine/aircraft/aerobat/step.py`,
    `machine/aircraft/design.py`, `tools/dev/stated.py`,
    `tests/test_metacompiler_crafts.py`, `docs/findings/aerobat.md`,
    `docs/findings/aircraft.md`): removed typed `wing_chord_m` and `tail_arm_m`
    from `crafts.toml` (stated ceiling 74 -> 72) and derived the aerobat's
    planform wing area (0.346483 m^2), mean chord (`area / span`) and
    stabiliser quarter-chord arm (0.670573 m) directly from `aerobat_form`
    inside `machine.aircraft.compile`; aligned landed tail-pin elevator
    pull-back with `[TAIL_UP, TAIL_UP + RUN_EASE] * ROTATE_M_S` to eliminate
    post-touchdown relaunch (-0.40 m/s still-air touch, -0.25 to -0.35 m/s
    gusty) and decoupled opening descent from knife-edge roll entry
    (`airfield._DROP`) so the knife pass lower tip holds 0.040 m median
    (0.037 m min, `span` >= 0.958, 12/12 wind openings held; `test_aerobat`
    11/11, `test_metacompiler_crafts` 30/30, `test_compiled` 37/37,
    `test_metacompiler` 37/37, `test_structure` 3 655/3 655).
5. The robot's soles' friction a pyramid along them (`machine/stack/rounds.py`,
    `machine/stack/within.py`, `machine/stack/clipped.py`,
    `machine/stack/wbc.py`, `machine/senses/grip.py`, `wbc/src/wbc_rounds.c`,
    `wbc/src/wbc_cone.c`, `wbc/src/wbc_stack.c`, `tests/test_wbc.py`,
    `docs/findings/jerk.md`): replaced the world-axis sole friction square with
    a sixteen-sided pyramid rotated to each standing sole's horizontal floor
    frame (`floor_frame`, `CONE`) in `within.bounds` and `wbc_rounds.c`,
    circular radial friction cones with two-tangent striding projection in
    `rounds.faced`/`taken`, `clipped.bounded`/`pushed`, `wbc_rounds.c` and
    `wbc_cone.c`, floor-frame corner pyramids in `wbc._held`/`wbc_stack.c`, and
    `grip * COS16` inscription outside the dry envelope in `grip.sloped`,
    preserving bit-for-bit Python/C parity (0/12 668 apart); single-step
    saturated-friction torques agree within 1.1e-11 N m across 0, 11.25, 22.5,
    37, 45, 90, -45, -135 and 180 deg (`within` 3.0e-12, `taken` 1.1e-11,
    `clipped` 5.0e-12 N m), steady-walk head jerk holds 868-940 m/s^3 across
    all seven headings (distance 9.28-9.31 m), and every scene holds
    (`test_scenarios` 40/40, `test_errands` 21/21, `test_chair_seated` 5/5,
    `test_wasd` 30/30, `test_ortho` 34/34, `test_floor` 19/19, `test_wbc` 6/6,
    `test_wrench` 21/21, `test_wbc_core` 32/32, `test_mirrors` 33/33,
    `test_vectorized` 9/9, `test_platform` 55/55, `test_structure` 3 698/3 698).
6. A spent pack mid-turn-over (`machine/aircraft/aerokin.py`,
    `machine/aircraft/aerobatics.py`, `tests/test_quad.py`,
    `tests/test_aerobat.py`, `docs/findings/aerobat.md`, `docs/todo/flight.md`,
    `docs/TODO.md`, `docs/findings/pace.md`): bounded low-altitude lateral
    acceleration in `aerokin.step` by the frame's dimensionless propeller-tip
    floor clearance (`(h + DISC_M - DISC_HALF_M) / quad.reach()`) alongside the
    inverted/high-altitude spent abort in `aerobatics.fly`, preventing the
    0.45 m `orbit`/`unwind` homing tilt from dipping a rotor tip into the floor
    at h = 0.204 m; all 226/226 `spent_at` cuts across the quad's 52.02 s card
    (0.25 s grid plus every stunt's start, midpoint and peak tilt) land cleanly
    with zero strikes (`test_quad` 26/26, `test_aerobat` 11/11, `test_compiled`
    37/37, `test_aero_core` 30/30, `test_views_flying` 14/14,
    `test_views_quad` 30/30, `test_views_quad_flight` 19/19), and cleaned up
    stale `todo/host.md` references in `docs/TODO.md` and
    `docs/findings/pace.md`.
7. Tour seat rises gated on reached seat and errands refused while lying
    (`machine/way/tour.py`, `machine/way/errand.py`, `machine/process/gaits.py`,
    `machine/process/page.py`, `machine/texts/maneuver.py`,
    `machine/body/peripherals_cfg.py`, `lisp/humanoid/suite/moves.lisp`,
    `tests/test_floor.py`, `docs/findings/errands.md`,
    `docs/todo/protocol.md`): retired `todo/protocol.md` items 17 and 18;
    `HouseTour` now holds `rise_chair` and `rise_bed` until the robot reaches
    `seated` or `bed_rest` with prop support and no active playback, refined
    `chair-dismount` for clean bilateral rise, and refused walk errands
    (`exit_door`, `sit_chair`, `lie_bed`) by name while in `floor_rest` without
    falling (`test_floor` 3/3 chair and bed tour steps across -1e-4, 0, +1e-4
    rad initial headings plus floor-lying errand refusal).
8. Per-craft reflected rotor inertia and blade-pitch inflow
    (`machine/aircraft/pull.py`, `machine/aircraft/polars.py`,
    `machine/aircraft/aeroblocks.py`, `machine/aircraft/quad.py`,
    `machine/aircraft/aerokin.py`, `machine/aircraft/so3_step.py`,
    `machine/aircraft/helicopter/*`, `machine/aircraft/ornithopter/*`,
    `machine/aircraft/aerobat/*`, `terminal/views/*/flight.py`,
    `tests/test_quad_pull.py`, `tests/test_aerobat.py`,
    `tests/test_helicopter.py`, `docs/findings/aircraft.md`,
    `docs/todo/flight.md`): retired `todo/flight.md` item 4; derived each
    craft's reflected rotor inertia (`pull.drive`) and collective-scaled
    blade-pitch inflow across both pages (`arm(..., slot=...)`) and MuJoCo
    suites (real inertia integration instead of instant speed steps), verified
    bit-exact across Python, NumPy and compiled C (`test_quad_pull`,
    `test_compiled` 37/37, `test_helicopter`, `test_aerobat`,
    `test_views_quad_flight`).
9. Aerobat turn-exit roll overshoot and straight-in-gusts bank
    (`machine/aircraft/design.py`, `machine/aircraft/helicopter/kit.py`,
    `machine/aircraft/so3_step.py`, `machine/aircraft/wingborne.py`,
    `machine/aircraft/wing_step.py`, `machine/aircraft/aerobat/observer.py`,
    `machine/aircraft/aerobat/step_obs.py`, `machine/aircraft/aerobat/law.py`,
    `machine/aircraft/aerobat/step.py`, `machine/aircraft/airfield.py`,
    `tests/aero_kit.py`, `tests/test_aerobat.py`, `docs/findings/aerobat.md`,
    `docs/todo/flight.md`): retired `todo/flight.md` item 5; added
    predictor-corrector spin ESO, regularized vertical-fin crosswind
    observation, wing-borne ground-track heading alignment, critically damped
    wing roll reference filter with `a_ff`, and curvature-feedforward plus
    critically damped path tracking (`airfield._followed`). Across 12-19 m/s,
    step-turn exit overshoot dropped from 8.49 deg to 0.14-1.45 deg, laid 15 m
    turn exit overshoot from 16.28 deg to 0.12-0.22 deg (74x reduction), and
    straight-in-gusts bank from 24.8 deg (5.1 m) to 3.56-4.18 deg (0.32-0.39 m)
    with full Python/NumPy/C parity (`test_aerobat_speed_bank`).
10. Quad, helicopter and ornithopter turn-exit, brake and reversal overshoot
    eliminated without slowing (`aero/src/aero.c`, `machine/aircraft/design.py`,
    `machine/aircraft/aerokin.py`, `machine/aircraft/so3_step.py`,
    `machine/aircraft/helicopter/law.py`, `machine/aircraft/helicopter/step.py`,
    `machine/aircraft/ornithopter/law.py`,
    `machine/aircraft/ornithopter/step.py`, `machine/aircraft/aerobat/law.py`,
    `machine/aircraft/aerobat/step.py`, `tests/aero_kit.py`,
    `tests/test_helicopter.py`, `docs/findings/aircraft.md`): added branchless
    predictor-corrector spin ESO in `aero/src/aero.c`, free-velocity feasible
    slew, spot anti-windup, damping boost, heading alignment and angular
    acceleration feedforward gated by `(1 - home)` (leaving course/racing
    `home = 1` untouched). Turn-exit overshoot (8 m/s, 80 deg/s -> 0) dropped
    from 14.34 / 11.42 / 9.39 deg to 0.77 / 1.51 / 0.00 deg (quad / heli /
    orni), 10 m/s -> 0 brake snap-back from 3.53-3.63 m to 0.041-0.045 m
    (80-88x less), +8 -> -8 m/s reversal velocity overshoot from 4.39-4.73 m/s
    to 0.00-0.03 m/s, while 0 -> 8 m/s t90 stayed at or improved on baseline
    (0.57 / 0.583 / 0.583 s vs 0.57 / 0.592 / 0.600 s) and course laps got
    faster (quad 14.16/14.14 s, heli 46.04 s, orni 45.72 s;
    `test_rotary_overshoot_and_speed`, `test_aero_core` 30/30, `test_compiled`
    37/37, Debug and Release STM32H753 firmware 0 warnings).
11. Aerobat still, constant-wind and gusty landings (`machine/aircraft/design.py`,
    `machine/aircraft/wingborne.py`, `machine/aircraft/wing_step.py`,
    `machine/aircraft/airfield.py`, `machine/aircraft/aerobat/law.py`,
    `machine/aircraft/aerobat/step.py`, `machine/aircraft/aerobat/step_obs.py`,
    `tests/aero_kit.py`, `tests/test_aerobat.py`, `docs/findings/aerobat.md`,
    `docs/todo/flight.md`): retired `todo/flight.md` item 6; added aerodynamic
    wing-low sideslip equilibrium bank (`bank_ff` canceling fuselage/fin
    crosswind side force) plus smooth tyre-contact attitude leveling (`on_gnd`)
    and `flare_tail_up = 0.25` in `flare`/`flare_np`, gated speed-brake nose
    pull-up off on descent (`plane_brake_up_lo = 0.95`), added predictive flare
    trigger and tighter final track gain (`final_track_wn = 1.8`,
    `final_speed = 10.5`, `final_pace = 3.5`), and verified 36/36 landings
    (still, 20 gusty finals, 8 constant-wind finals, 7 full-course gusty runs):
    touchdown -0.235 to -0.420 m/s (DOD < 0.50), centreline 0.035 m still and
    0.105-0.348 m in wind (DOD < 0.50), stopped at +1.7 to +27.4 m inside
    `RUNWAY_ALONG = (-20.5, 30.0)`, 0 strikes and 0 missed gates (`test_aerobat`
    13/13 including tightened -0.50 m/s course bound and 6-seed
    `test_aerobat_gusty_landings`, `test_compiled` 37/37).
12. The aerobat in wind and CARE LQR rotary rocking elimination
    (`machine/solver/loops.py`, `machine/aircraft/design.py`,
    `machine/aircraft/solved.py`, `machine/aircraft/compile.py`,
    `machine/aircraft/course.py`, `machine/aircraft/aerokin.py`,
    `machine/aircraft/so3_step.py`, `machine/aircraft/wingborne.py`,
    `machine/aircraft/wing_step.py`, `machine/aircraft/airfield.py`,
    `machine/aircraft/aerobat/{observer,step_obs,law,step}.py`,
    `machine/aircraft/helicopter/step.py`,
    `machine/aircraft/ornithopter/{observer,step}.py`,
    `terminal/views/helicopter/flight.py`, `tests/aero_kit.py`,
    `tests/test_metacompiler_solver.py`, `tests/test_helicopter.py`,
    `tests/test_aerobat.py`, `tests/platform_laid.py`,
    `docs/findings/{aerobat,aircraft,quad}.md`, `docs/todo/flight.md`,
    `docs/TODO.md`): retired `todo/flight.md` item 2 (`The aerobat in wind`);
    fixed aerobat 50 Hz `plan`/`step` rudder porpoising on the live two-board
    page, 180 deg wing-roll unwrap deadlock, low-airspeed fin crosswind
    observer attenuation and gusty turn tracking to achieve 0/22 strikes across
    `still`, `calm`/`constant`/`changing`/`gusty`/`turbulent` (seeds 1/3/7) and
    six 400 s tours (seeds 1..6), and added double-integrator CARE LQR
    (`loops.lqr`, `loops.lqr_zeta`) for overshoot-free attitude damping
    ($\zeta = 0.762$) and speed-blended hover/hold control (`LQR_KP = 4.28`,
    `LQR_KD = 4.63`, `LQR_HOME_K = 2.59`, `home_brake_share = 0.50`) plus
    ornithopter beat-rate ESO demodulation. Four-metre hover steps drop 31-34 %
    in `t90` (`2.39 -> 1.57 s` quad, `2.54 -> 1.75 s` heli, `2.52 -> 1.74 s`
    orni) with zero overshoot (`-0.002` to `-0.003 m`) and 32-50 % tighter
    gusty hover (`0.010 / 0.014 / 0.015 m`), with full bit-exact
    Python/NumPy/C parity (`test_aerobat` 14/14, `test_helicopter` 22/22,
    `test_metacompiler_solver` 32/32, `test_quad` 26/26, `test_quad_course`
    21/21, `test_quad_streams` 55/55, `test_platform` 55/55, `test_structure`
    3 713/3 713).
13. Aerobat torque-roll tail-fin stabilization and peak-envelope obstacle
    course (`machine/aircraft/design.py`, `machine/aircraft/so3_pack.py`,
    `machine/aircraft/airfield.py`,
    `machine/aircraft/aerobat/{__init__,airframe,observer,step_obs,law,step}.py`,
    `lisp/aircraft/flights/aerobat.lisp`, `tests/aerobat_kit.py`,
    `tests/aero_kit.py`, `tests/test_aerobat.py`, `docs/findings/aerobat.md`):
    pinned the aerobat's tail fin during hover `torque-roll` via 4-angle roll
    quadrature, center-of-percussion cyclic feedforward (`TAIL_PIN_M`),
    softened hover-spin horizontal LQR (`spin_kp_share = 0.80`,
    `spin_kd_share = 0.50`), latched gust altitude margin (`M_TR_MARG`),
    unlocked yaw-rate ceiling (`lean_top`), 220 deg/s `torque_roll` and 7.5 s
    settled `prop-hang`, reducing tail-fin excursion from 9.6 to 0.8 cm still
    (0.1 deg tilt), 15.4 cm / 7.9 deg to 4.1 cm / 1.7 deg in 4 m/s wind, and
    turbulent vertical bob from 13.0 to 4.2 cm with bit-exact Python/NumPy/C
    parity (`0.00e+00`); tightened the airfield obstacle course from 519 to
    447 m (19.0 m/s cruise, +2.0 m/s knife, 11 m turns, 50 deg / 12 m high-G
    slalom, 0.9 m limbo, 8.5 m hoop, 4.4 / 4.6x2.7 / 5.6 / 2.85x4.4 m gates,
    9.5 m/s vertical pace, 60 m/s^2 lean), dropping still laps from 27.1 /
    31.9 s to 21.2 / 23.4 s at 20.6 m/s and 3.60 g with 0/22 live-page strikes
    and 0/24 gusty/turbulent misses (`test_aerobat` 16/16, `test_compiled` 3/3,
    `test_helicopter` 22/22, `test_platform` 55/55, `test_structure`
    3 725/3 725).
14. Full-runway aerobat knife-edge pass and torque-roll walk
    (`machine/aircraft/airfield.py`, `machine/aircraft/aerobat/airframe.py`,
    `lisp/aircraft/flights/aerobat.lisp`, `tests/aerobat_kit.py`,
    `tests/test_aerobat.py`, `docs/findings/aerobat.md`): extended
    `airfield.PASS_M` from 74 to 106 m so full knife-edge (`|knife| > 0.99`,
    wings within 0.94 upright, lower tip 5 cm over asphalt) spans
    `-28.2..+51.9 m` across all of `RUNWAY_ALONG = (-20.5, 30.0)`, placed
    `prop-hang` (5.5 s, `wing = 0.0`) at the near threshold `PROP_HANG_AT`,
    and replaced the stationary `torque-roll` stage with the flat-top
    cosine-ramped trapezoidal giver `airfield.torque_roll` (`2.2 m/s`, `3.0 s`
    ramps, `libm.sin`, `wing = 0.0`, `220 deg/s`, `rolled` gate), preserving
    `len(CARD) == 22` and spectator framing; `torque-roll` walks `-20.5..+30.3 m`
    with 0.5 cm mid-runway cross-track tail excursion (0.77 deg tilt ripple,
    1.3 cm vertical bob still; 3.5 cm / 1.36 deg / 1.9 cm in 4 m/s wind), 0/22
    live-page wind and 6x400 s tour strikes (`test_aerobat` 16/16,
    `test_helicopter` 22/22, `test_views_inset` figures 7/7, `test_platform`
    55/55, `test_structure` 3 737/3 737).
15. Full-runway rolling harrier tail stabilization and Futaba Mode 2 RC
    transmitter overlay (`machine/aircraft/airfield.py`,
    `machine/aircraft/design.py`, `machine/aircraft/wingborne.py`,
    `machine/aircraft/wing_step.py`, `machine/aircraft/aerobat/{law,step}.py`,
    `lisp/aircraft/flights/aerobat.lisp`, `coaxial/graphics/{rc_tx,craft_view}.py`,
    `terminal/views/show_quad.py`, `terminal/views/quad/keys.py`,
    `tests/{aerobat_kit,platform_laid,test_aerobat,test_views_gnarly}.py`,
    `docs/findings/aerobat.md`): re-laid the aerobat opening into three
    full-runway back-and-forth passes (`knife pass` `-33.9..+42.3 m` with
    canopy toward spectator, `rolling harrier` `-17.6..+35.9 m` back to the
    near threshold, `torque-roll` `-20.6..+30.3 m` with unlocked `lean = 15.0`
    and 3.0 s `prop-hang` catch); replaced the roll-oscillating `ka` pitch
    blend in `wingborne.plane` / `wing_step.plane_np` with 4-point roll-averaged
    aerodynamic bisection, damped vertical roll loop (`roll_kd_share = 0.35`)
    and softened lateral tracking (`roll_track_wn = 1.05`,
    `plane_roll_lat_share = 0.75`), cutting rolling-harrier pitch ripple from
    44.1 to 3.6 deg still (2.5 deg in 4 m/s wind), tail vertical excursion from
    1.02 to 0.35 / 0.18 m, and cross-track tail excursion from 0.77 to 0.22 m
    with 0/22 wind strikes; added the bottom-center Futaba Mode 2 dual-gimbal
    Braille transmitter widget (`coaxial.graphics.rc_tx`, `J:TX`) across quad,
    helicopter, ornithopter and aerobat views (`test_aerobat` 17/17,
    `test_views_gnarly` 8/8, `test_views_inset` 30/30, `test_views_retro`
    17/17, `test_views_quad_flight` 19/19, `test_views_flying` 14/14,
    `test_compiled` 3/3, `test_platform` 55/55, `test_structure` 3 756/3 756).
16. Craft-headroom courses for quad, helicopter and ornithopter
    (`machine/aircraft/{course,course_line}.py`,
    `machine/aircraft/{helicopter,ornithopter}/__init__.py`,
    `terminal/views/{helicopter,ornithopter}/flight.py`,
    `tests/{quad_course_kit,test_quad_course,test_helicopter,test_sweep}.py`,
    `tests/{test_views_inset,platform_laid}.py`,
    `docs/{TODO.md,todo/flight.md}`,
    `docs/findings/{aerobat,aircraft,quad}.md`): retired `todo/flight.md` item
    2 (`The courses on what the crafts have`); replaced hardcoded `PULL = 0.25`
    and shared `TWIN_WAYS` / 2.2 g with derived headroom spheres
    (`course_line.quad_pull_share`, `course_line.correction_reserve`,
    `course.craft_sphere`, `course.craft_card`, `course.craft_setup`), giving
    scale-invariant `PULL = 0.4631` (4.63 g, 12.49 / 12.51 s laps) for the
    quad, 2.70 g (`HELI_WAYS`, 18.24 / 18.06 s, inflow 15.46 m/s, swing
    0.274 s) for the helicopter, and 3.05 g (`ORNI_WAYS`, 18.08 / 17.88 s,
    inflow 12.21 m/s, swing 0.225 s, 4-wing drag) for the ornithopter, with
    branchless `course.braked` / `course.flown` and live-page dynamic
    `course_sphere(have)` derating; all three crafts clear 49/49 ideal winds
    (still, 12 kept, 36 turbulent) plus live-board flights with 0 strikes
    (`test_quad_course` 23/23, `test_quad` 26/26, `test_quad_streams` 55/55,
    `test_helicopter` 23/23, `test_sweep` 6/6, `test_views_inset` 30/30,
    `test_views_quad_flight` 19/19, `test_views_flying` 14/14, `test_aerobat`
    17/17, `test_views_gnarly` 10/10, `test_compiled` 3/3, `test_platform`
    55/55, `test_structure` 3 776/3 776).
17. Branchless SIMD and SoA DoD sweep across wayfinding, vision and 3D raster
    (`tools/cores/{way,vision,vision_grid,raster_fsaa,raster_drape}.c`,
    `tools/cores/{raster_retro,quick,quick_part}.c`,
    `tools/cores/{vision,raster_braille}.py`, `tests/test_vectorized.py`,
    `docs/findings/host.md`): SoA tile SIMD in `way.c` (`wy_gaps` 13.3 -> 5.1,
    `wy_costed` 4.3 -> 2.6 ms), SIMD `vs_census_rows`, division-free
    `vs_grid_cc` (42.6 -> 9.8 / 2.4 -> 0.9 ms), dirty-bbox `lit_mesh_fsaa`
    (2.37 -> 0.62 ms), SoA `raster_drape.c`, empty-tile `rs_flir_grade`
    (0.35 -> 0.013 ms) and C-API `unpack_overlay` (~3.2 -> 0.028 ms), gated
    in `test_vectorized` (10/10).
18. The door charged walking ([errands](findings/errands.md)): F's door errand,
    said mid-walk - the page's click on the door says F's offer since 3979e2f0 -,
    walked out past the line at 40696eaf in 9 of 9 starts spread 0.02 rad and
    0.05 s about test_errands' own, no fall, met at 6.0-21.6 s
    (`tools/sim/offered.py door --jobs 9`).
