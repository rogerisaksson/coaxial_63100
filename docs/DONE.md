# Done

What left [TODO](TODO.md), the oldest first; a line's numbers are in the file
it names. A closed item is cut from the list and gets its line here, last;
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
4. The aerobat's aerodynamics from its form (`machine/aircraft/aerobat_form.py`,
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
