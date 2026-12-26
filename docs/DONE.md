# Done

What left [TODO](TODO.md), the oldest first; a line's numbers are in the file
the line names. A closed item is cut from the list and gets a line here, last;
the two hundred and sixty-five before these: [DONE_1-50](DONE_1-50.md),
[DONE_51-100](DONE_51-100.md), [DONE_101-150](DONE_101-150.md),
[DONE_151-200](DONE_151-200.md), [DONE_201-250](DONE_201-250.md),
[DONE_251-265](DONE_251-265.md).

1. Craft-headroom courses for quad, helicopter and ornithopter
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
2. Branchless SIMD and SoA DoD sweep across wayfinding, vision and 3D raster
    (`tools/cores/{way,vision,vision_grid,raster_fsaa,raster_drape}.c`,
    `tools/cores/{raster_retro,quick,quick_part}.c`,
    `tools/cores/{vision,raster_braille}.py`, `tests/test_vectorized.py`,
    `docs/findings/host.md`): SoA tile SIMD in `way.c` (`wy_gaps` 13.3 -> 5.1,
    `wy_costed` 4.3 -> 2.6 ms), SIMD `vs_census_rows`, division-free
    `vs_grid_cc` (42.6 -> 9.8 / 2.4 -> 0.9 ms), dirty-bbox `lit_mesh_fsaa`
    (2.37 -> 0.62 ms), SoA `raster_drape.c`, empty-tile `rs_flir_grade`
    (0.35 -> 0.013 ms) and C-API `unpack_overlay` (~3.2 -> 0.028 ms), gated
    in `test_vectorized` (10/10).
3. The door charged walking ([errands](findings/errands.md)): F's door errand,
    said mid-walk - the page's click on the door says F's offer since 3979e2f0 -,
    walked out past the line at 40696eaf in 9 of 9 starts spread 0.02 rad and
    0.05 s about test_errands' own, no fall, met at 6.0-21.6 s
    (`tools/sim/offered.py door --jobs 9`).
4. Seated 1-jet leg posture manifold (`machine/law/postures.py`,
    `machine/law/motion.py`, `machine/moves/cascade.py`,
    `machine/stack/chain.py`, `wbc/src/wbc_chain_tasks.c`,
    `tests/test_postures.py`, `docs/findings/support.md`,
    `docs/todo/scenarios.md`): retired `todo/scenarios.md` item 13 (*"The
    robot's posture a 1-jet a manifold"*). Replaced `postures.seat` with the
    exact hip-to-ankle chord IK using sensed sole tilt `y[TILT]`, transferred
    resting passenger-leg weight (`_REST_LEG`) and bracing palmar share onto
    `ISCHIAL` in `motion.control`, bypassed `SLEW_S` lag on passive hung
    distal joints (`PASSIVE_LEG`) while driving the hung hip from
    `canonical-posture-soa-atlas`'s `ischial-seated` origin (`SEAT_HIP = 1.48`)
    and pitch column (`SEAT_PITCH = 0.55`) against sensed pelvis pitch in
    `cascade.opening`, and applied `POSTURE_KD` to the hung sagittal hip in
    `chain.tasks` and `wbc_chain_tasks.c`. Across 694 seated passes in
    `chair`, asked (hip, ankle) error holds 0.77/0.18 deg left and
    0.74/0.18 deg right (`< 1.0 deg`, crouch 34-43 deg), with zero scene
    regressions (`test_postures` 9/9, `test_chain` 11/11, `test_wbc_core`
    33/33, `test_compiled` 42/42, `test_chair_seated` 7/7, `test_ported` 20/20,
    `test_wrench` 21/21, `test_floor` 23/23, `test_scenarios` 40/40,
    `test_errands` 35/35, `test_structure` 5 034/5 034, `test_layout` 63/63,
    `test_mirrors` 43/43).
5. Aircraft continuum, Dryden spatial eddies and instrument-aided flights
    (`machine/library/world.toml`,
    `machine/aircraft/{design,compile_parts,weather,senses,ins,servoed}.py`,
    `terminal/views/helicopter/flight.py`, `tools/sim/{flights,decked}.py`,
    `tests/{test_quad,test_helicopter,test_aerobat,aerobat_kit}.py`,
    `docs/{TODO.md,todo/flight.md}`,
    `docs/findings/{air,aircraft,aerobat}.md`): retired `todo/flight.md` (*"The
    crafts' continuum"*). All 22 aircraft law modules hold zero data-threshold
    branches, and every stage change on the helicopter, the ornithopter and
    the aerobat keeps control step and angular acceleration within the adjacent
    stages' own maxima (`land` max step 0.232 < 0.50). Replaced fixed eddy
    times with Dryden's spatial scales (`weather.EDDY_M` = 15.0 m,
    `weather.EDDY_DISC_M` = 2.0 m, `weather.RISE_M` = 1.0 m) using the
    two-stage integral correlation time L / (2 V). Wired `senses.eyes` and
    `senses.told` across the live pages, `decked.py` and the gusty gate
    courses: 49/49 deck flights land with zero strikes, all three live pages
    clear wind runs with zero strikes, and the three crafts clear their gusty
    courses on instruments (`helicopter` 1.07, `ornithopter` 1.14 cyclic step;
    `aerobat` 18/18 gates, 0.067 m off centreline, -0.418 m/s touch).
6. Step 4 equinus reachability and forefoot-first seat step-down
    (`machine/law/somatic.py`, `tools/cores/{quick_glue,played}.py`,
    `machine/process/{joints,bank}.py`, `machine/moves/{phases,sensed}.py`,
    `wbc/{inc/wbc_move.h,src/wbc_sensed.c}`,
    `lisp/humanoid/suite/moves.lisp`,
    `tests/{reachability_kit,test_ported,test_wrench,test_chair_seated}.py`,
    `docs/{todo/protocol,findings/kernel,findings/seat}.md`): retired
    `todo/protocol.md` item 3 (*"Step 4, reachability"*). Wired
    `modulate-kinematic-reachability`'s 0.58 rad talocrural plantarflexion slew
    and Achilles series-elastic quality factor `Q = 1.65` into
    `somatic.equinus_ankle` (upright-gated above `seated.POPLITEAL` and off in
    supine/unborne poses, mirrored on `quick_glue.py`'s fast path). Separated
    `forefeet` (toes + metatarsal ball), `balls`, and `heels` in
    `joints.bodily`, `phases.py`, `sensed.py`, `wbc_move.h`, and `wbc_sensed.c`
    with `:forefeet` and `:heels` phase ends; `chair-dismount` now catches on
    the forefoot plantarflexed (10.0 deg, `fore >= 0.78`, `ball >= 0.12`,
    `heels == 0 N`) in `:vault` before `:lean` lowers the robot's heels onto
    the floor under the carpal boost, standing cleanly off the 0.45 m fixed
    chair (`t_ball = 0.11-0.12 s < t_heel = 0.78-0.80 s` across wobbles) and
    the 0.47 m loose 5 kg lodge chair (`t_ball = 0.15 s < t_heel = 1.29 s`,
    `heel_at_ball = 0.0 N`, `test_errands` rise `< 6.0 s`).
7. Lengthwise mattress support and rise held across lodge bed errands
    (`tools/sim/{house,offered}.py`, `tests/test_errands.py`,
    `docs/{todo/scenarios,findings/errands}.md`): retired
    `todo/scenarios.md` item 1 (*"The robot's support, whatever bears the
    weight"*). Exposed world-truth `house.on_bed(world, furn=None)` checking
    pelvis, head, feet and toes over the active mattress (`bed` or
    `bed_mattress` via `mj_name2id`) within 30 deg of the mattress's long axis
    (`LENGTHWISE_TAN = 0.577`) with 0.0 N on the floor, wired it into
    `offered.reached` and `offered.described`,
    `test_chair_and_bed_seated_and_rising` (`bed_foot_behind`), and
    `test_multi_pose_bed_settle_and_randomized_scenarios` (dock, lengthwise
    lie with 0 N floor load, and `rise_bed` to `stand`). All 9/9
    `offered.SPREAD` starts and 3/3 multi-pose lodge starts (`lodge`,
    `csv_rec`, `south_face`, verified across 5 wobbles each, 24/24 runs) lie
    lengthwise (17.8-33.5 cm lateral and 20.3-25.8 cm longitudinal margin,
    0.1-14.3 deg off axis, 0.0 N floor load) and rise to `stand` (322-330 N,
    surety 0.95; `test_errands` 39/39, `test_floor` 23/23, `test_spread` 37/37,
    `test_layout` 71/71, `test_structure` 5 070/5 070).
8. Doorway exit line held within 3 cm across lodge starts
    (`machine/way/{dock,corridor}.py`, `tools/sim/doorway.py`,
    `tests/{doorway_arm_kit,test_errands}.py`,
    `docs/{todo/wayfinder,findings/doorway}.md`): retired `todo/wayfinder.md`
    item (*"The line through a door kept"*). Bounded `exit_door` in
    `dock.LANDS` to `2.0 * poise.MARGIN_M` (3.6 cm, centring `dock.placed`
    within `poise.MARGIN_M` = 1.8 cm) and gated `corridor._through_door`'s
    in-stride `flows` on projected sill crossing within `lat_tol`, place and
    stop within `0.5 * lat_tol`, and heading within `0.5 * modal.LIST_RAD`.
    Across all 108 lodge starts: 108/108 out, 0 falls, 0 arm post contacts,
    1.14 cm median (-0.08 cm signed), 100/108 (92.6 %) under 3 cm (baseline
    106/108, 1 fall, 2 post contacts, 63/106 under 3 cm); across the 36-exit
    ensemble (`doorway.exits`), 36/36 out, 0 falls, 0 post contacts, 0.89 cm
    median, 4.69 cm max, and 34/36 (94.4 %) under 3 cm (34, 34 and 35 across
    -1e-4, 0 and +1e-4 rad), held in `test_errands` (`test_errands` 40/40,
    `test_wayfinder` 19/19, `test_docks` 22/22, `test_turn_entry` 41/41,
    `test_platform` 88/88, `test_spread` 40/40, `test_layout` 71/71,
    `test_structure` 5 070/5 070).
