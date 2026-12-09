# Done

What left [TODO](TODO.md), the oldest first; a line's numbers are in the file
it names. A closed item is cut from the list and gets its line here, last;
the two hundred before these: [DONE_1-50](DONE_1-50.md),
[DONE_51-100](DONE_51-100.md), [DONE_101-150](DONE_101-150.md),
[DONE_151-200](DONE_151-200.md).

1. The robot's DC link (`machine.body.dclink`): its packs, their BMS and
    the robot's boards' capacitance under its drives' power, bled on the
    robot's boards' d axes past the text's onset; under its 60 V through every
    scene, a hop down's landing 58.93 V (test_kernel.py,
    [kernel](findings/kernel.md)).
2. The robot's blind field (`machine.senses.field`): the kernel's admittance
    seek down where its rows wait on a seat not bearing it; a
    chair lower than seen found and sat on, a chair pulled before it bears the
    robot a squat (test_kernel.py, [kernel](findings/kernel.md)).
3. The somatic manifolds on the robot's observer (wbc_gmo.c, 8 manifolds): its
    forefoot by its soles' centre of pressure, its thighs' backs, its
    forearms' and carpal heels' shove; read against its skin walking,
    seated and lying ([kernel](findings/kernel.md)).
4. The robot's right-invariant EKF on SE_2+2(3) (`machine.senses.inekf`) beside
    its estimate: IMU and its soles' contacts by the observer's weights; walking
    0.039 m along the floor and 0.004 in height in 7.2 m where its estimate
    0.060 and 0.041 (test_kernel.py, `tools/sim/drifted.py`).
5. The kernel's two master texts as given, a module a file (26): the
    22-capsule body schema, the AST-to-SoA lowering - its functions
    evaluated as written -, the somatic schedule folded into the room's; the
    protocol's list rewritten to its seven steps and five tests.
6. The SoA ABI and the lowering (`machine.texts.lowering`, wbc_soa.h): a gait
    folded into a bank of the text's fields at its offsets over the robot's
    nominal's, a biquad a node seeded on its value, the manifolds'
    weights, the capsules; carried over its link's table, the robot's
    loop's biquad in C bit for bit; swapped settled, a step of 8.6e-7 where
    unseeded 0.30 ([kernel](findings/kernel.md)).
7. The robot's body schema (`machine.law.schema`): the kernel's 18 capsules on
    the robot's skin, its 13 pairs' clearances, the robot's posture held to each
    near pair's ECBF in its mass's metric, each floor raised by its
    braking distance through the robot's drives' back-EMF bounds
    (`machine.body.bemf`); walking every pair clear of its floor
    ([kernel](findings/kernel.md)).
8. The robot's law's torque box the robot's drives' back-EMF bounds
    (`machine.body.bemf`, `machine.stack.shrunk`): each driven joint's bounds by
    its speed on the robot's link's volts inside its clamp, in the robot's
    python step, wbc_step.c and the board's wbc_shrunk.c: the robot's ask shrunk
    to the robot's clamps, each drive clipped to its bounds, the robot's C twins
    as the robot's python ([kernel](findings/kernel.md)).
9. The insert's phase-margin probe (`machine.law.margin`,
    `tools/sim/margin.py`): the text's lock-in at 15, 22, 30 and 38 Hz, each in
    its turn, on the robot's loop broken at a drive's torque; a known loop read
    within 0.11 dB and 1.7 deg; the robot's gearboxes in, the robot's hip's loop
    at 22 Hz past 0 dB with 25 deg ([kernel](findings/kernel.md)).
10. The robot's things as the room's boxes (`machine.law.schema`,
    `machine.body.capsules` the kernel's capsules apart); its arms'
    shield against them through their elbows tried and undone: at a doorway's
    jamb it spared no strike and halved the robot's shoulder's yield
    ([kernel](findings/kernel.md)).
11. The wayfinder's gauge (`machine.way.wayfinder`, `tools/sim/doorway.py`): the
    robot's trunk twisted through the gap 0.6 s ahead; the lodge's door ajar at
    0.8 of its shoulders passed, its waist 28 deg, its arms 55 mm clear
    ([kernel](findings/kernel.md)).
12. The robot's map (`machine.eyes.registry`): the kernel's 256 slots of what
    the robot's looks told it within its eyes' frustum, a thing
    matched to a slot of its kind within its position's precision, weighed by
    the text's log-odds, blind spots kept 45 s and swollen, a mover at its
    velocity; 45 of the lodge's 53 boxes after the robot's bed errand
    ([kernel](findings/kernel.md)).
13. QUIT on the front page, Q and Enter on it; the RS485 plate tells its CRC
    from the robot's wear's drift alarms (WEAR), SERVICE's row named wear.
14. The robot's buses through a noisy line (`edge.noise`, `edge.burst`,
    wbc_sil.c): a corrupt frame refused once and resent the next pass; a bus
    refusing past its horizon 1/omega (306 passes) turns the robot's
    drives off till a restart; Renode's limb takes the same noise on its socket
    (test_buses).
15. The tube on and off (`terminal.ui.tube`), a retro set's switch: a dot over
    the shell's text, a line, the front page unfolding from it; the last frame
    folded to a line and a dot on leaving, 0.4 and 0.3 s.
16. The suite's side-lie (side_lie.lisp): perched on the bed's edge, a
    trochanteric pendulum along it; its handler (`acts._pendulum`) refuses
    the roll past the robot's modes' reach by name, its gym's lie_bed
    kept. stunts_base.lisp renamed motion.lisp.
17. The robot's eyes' things as its registry's looks under
    `physics.SIGHT` (`sight.told`, `vision.LOOKS`), the world's boxes their
    stand-in without it; the chair, table and bed told within 0.10 m.
18. Tour's corner on the robot's closing speed toward the stop (`se2.closing`),
    a spin's drift away no approach; the brake's wire by the gait it was told,
    not its sway's phase: the chair errand sits at 23.7 s where 25.5.
19. The kernel's Coulomb slide as an ask of the robot's step (`wrench.step`, the
    C step and its mirror): a pressing contact's tangential rows freed, its
    friction the kinetic one given, its normal force capped; unasked, the step
    to the bit as before. Measured on the chair's edge sit.
20. A slide said by the robot's text: `(slide v)` in a phase's task constraints
    (`ortho.SLIDE`, the row 304 bytes), carried by its latent (`latent.SLID`,
    wbc_law.c alike) to its step's ask; nothing said, nothing moved.
21. The kernel's reachability on the robot's loop (`machine.law.somatic`): each
    leg's reach over its leg's length rolls its sole's centre of
    pressure onto its ball from 0.86 to 0.98 of it by the furniture's told
    share; the slide's ask laid there too. Standing and sat on the chair,
    nothing moves.
22. The robot's seat one patch of its step (`pressed.patch`,
    wbc_patch.c): its contacts' split pinned as felt; the Coulomb regime as the
    step feels it (`rounds.pushed`, past SLIDE_M_S), the text's slide its cap;
    what bears the robot's capped as told over every patch, no lower than the
    lever's rule; the rise's lean panned to its soles at the handover's
    0.82, its legs' springs back with it, the robot's neck braced
    seated. The chair laid 2e-4 rad either way sat (main fell at -2e-4), square
    and +2e-4 risen at roll 2.4 deg, the dock stood, the robot's walk as it was;
    the -2e-4 rise stays open (protocol 5).
23. The robot's loop's layers live (`machine.process.introspect`,
    findings/introspect.md): latent, impedance and wrench a JSON line each law
    pass to any client attached, every field named from its code's constants;
    idle 604 us a pass where 615 without, 875 read.
24. The robot's telemetry gated (`machine.rig.gate`, `machine.rig.streams`,
    findings/ introspect.md): its analyzers beside its loop, a trigger's half
    swing before and after written gate after gate, 11 streams on their own
    clocks interleaved in time with their metadata; every gated section its
    passes' own to the bit (test_gate), the page's snapshots matched.
25. The robot's pose laid within its joints' stops
    (`physics.World.reset`): its fingers, held a fist at 80 deg, laid at
    the stand's 18 snapped in at 893.5 deg/s each lay, its wrists at
    69.1; now 0.4 and 3.8, its walk as it was (findings/introspect.md).
26. HUMANOID's prompt on its own model (`gynoid.MODELS`, gemma4:e4b: 4.6
    GB on the card where 12b held 8.1), warmed as the page opens and at
    `/`, released as it closes; the Ollama host 127.0.0.1, where localhost
    paid 2.04 s a request: a prompt 2.42 -> 0.11 s, a board-chat question
    8.0 -> 1.4 s (MODELS.md).
27. The robot's classifier on MuJoCo's furniture painted into its map
    (test_sight): each piece's kind, place and floor hull within a voxel at 0.05
    m, the bed moved and turned; a map's voxel its own (`voxels.Map`), the
    robot's eyes' at the 0.1 m they fill; a look's `things` 994 -> 174 ms at
    0.05 m (findings/sight.md).
28. The robot's fake camera, a vision SIL (`machine.eyes.camera`): the robot's
    eye's frames shot on the card where the world runs, its map and
    classifier in a process of their own, its things a look later; the
    robot's loop 1.09 x flat out with it, 1.08 without; a structure told in
    pieces by its cells (test_camera).
29. The rotor page's segments read its feed once a frame in test_views_segments:
    the stepper went 52-80 of 60 degrees under a full run, 56 and 52 on 24
    copies side by side.
30. Both workflows green on main, the offline gate whole on GitHub's
    runner on 3.12 and 3.14: Linux's chair rise, the camera's chair back,
    the replays' walk_turn_right, leap's stride leap and hop, the snow's
    wobble, the sat rise and the floor's scoot red there no more; 124 of
    130 suites, none red (findings/host.md).
31. The gate whole on GitHub's runner, test_wasd 28 of 28 on both jobs at
    587.0 and 593.9 s; each suite's work the runner's own measure in
    tests/work.json (`machine_detector.py --keep --tail`: 19 rows raised,
    none lowered) (findings/host.md).
32. WASD as asked (`humanoid_keys.twist`): A D turn the robot, in place
    alone and on an arc with W S; Q E sidestep; held on the page's worker
    by test_wasd.
33. The robot's buses ride a refused frame (`wbc_sil.c`,
    `machine.senses.edge`): a corrupt broadcast refused by every board on
    its CRC, each holding its last setpoint, the next pass sending anew; a
    bus refused past its balance's horizon (306 passes) raises BusFault,
    every drive off (test_buses).
34. The robot's corners rounded on arcs it walks (`route.rounded`): each
    of A*'s corners on the widest arc its map's free cells and its legs
    give, its turn told round it, a stop only where no arc of its slowest
    walk fits: 59 of the lodge's 60 corners, where a B-spline fitted 3 of
    56 plans (test_sight, [errands](findings/errands.md)).
35. The host workflow green on main: on-line identification
    (test_sysid_live) 7 of 7 within its 0.4 N m knee limit on both
    workflows.
36. `wbc_blas`'s matmul against numpy 2.5 (`wbc/src/wbc_blas.c`): non-unit
    or negative-strided views packed into contiguous buffers before gemm
    (and reversed-stride vectors in gemv), matching numpy 2.5 bit for bit
    on strided views (test_qp).
37. The surety field reads `out[latent.HELD_TO]` (`machine.law.surety`,
    `wbc_surety.c`): the accidental `out[latent.ZMP]` read (drive phase
    `PSI[DRIVE]`) replaced with the target row's ZMP hold and a 0.53
    stride-borne floor, paired with an 8 deg vault forward lean and 6 deg
    dismount spine target (`moves.lisp`) and under-seat stereo voxel
    filtering (`dock.py`); held across test_scenarios 40/40, test_errands
    21/21, test_chair_seated 5/5 and offered.py chair 9/9
    ([scenarios](findings/scenarios.md)).
38. The buses' errors told apart (`terminal.boards`,
    `terminal.views.humanoid_column`): `EmulatedLimb` splits `arm_refused`
    from `write_lost`, `badge` takes `crc_err` separately, and the column
    names CRC errors, lost writes and refused arms on `modbus` and
    `refused` rows without reading as drive trips (test_buses,
    test_views_humanoid).
39. A corrupt request costs each bystander one comm error
    (`comms/src/link.c`): `take()` returns whether bytes arrived and
    `link_poll()` calls `pump()` only on drained bytes, stopping empty
    polls from tripping false t3.5 framing errors after a corrupt frame;
    Renode 3-node limb `[1, 1, 1]` where `[7, 5, 3]` / `[3, 5, 1]` before
    (test_buses, [emulation](findings/emulation.md)).
40. A slot taken on a full map met as its new thing
    (`machine.eyes.registry`, `wbc_registry.c`): evicted slots reset
    `kind`, `ahead`, `cov`, `turn`, `seen_at`, `clear` and `ids` on the
    eviction path, matching C and numpy bit for bit and verified on a full
    256-slot map (test_registry, [sight](findings/sight.md)).
41. The robot's prompt on the page's model (`coaxial_ollama.gynoid`,
    `machine.texts.says`, `test_live_gynoid.py`): pure string enum with
    `'none'`, trimmed single-clause op descriptions, `RISE_OF` posture
    hints and distinct descriptions for shared-patch rise rows; 9 of 9
    across 3 consecutive runs on `gemma4:e4b`, including `'res dig'` lying
    and seated `'stand up from the chair'` ([MODELS](MODELS.md)).
42. `native://` idle-limb frame cost and full-body SIL wiring
    (`board/src/board_sto.c`, `board/fake/fake_uart.c`,
    `board/native/native_body.c`, `tools.cores.native_body`,
    `machine.world.physics`, `machine.rig.modes`): `Board_StoKeepalive`
    stays quiet when `AFE_ON` is low and `MOE` is clear, dropping 4-node
    idle-limb latency from 19-32 ms (50 ms max) to 9.1 ms wire time; all
    21 driven joints wired across five extremity buses (`World.wire_native`,
    `worker.session(tier='native')`, `modes.TIERS`) running 50 kHz FOC,
    STO interlock and 10 Mbit/s CRC-16 Modbus RTU frames in lockstep with
    MuJoCo (2.83 m walk in 12 s, 0 falls, 0 comm errors, 0 overruns;
    dropping STO pilot trips all 21 breaks; test_native_body, test_gynoid,
    [emulation](findings/emulation.md)).
43. The robot's loop's Python round its compiled parts and MuJoCo
    (`wbc/src/wbc_world.c`, `wbc/test/harness_world.c`,
    `tools/cores/quick_law.c`, `quick_loop.c`, `quick_glue.c`,
    `tools.cores.quick_law`, `tools.cores.quick_glue`,
    `machine.law.motion`, `machine.process.worker`, `machine.world.steps`):
    fused MuJoCo substep loop in `wbh_world_advance`, moved hot 1 kHz and
    law-pass glue (`given`, `shielded`, `held`, `beside_fill`, `drives`,
    `told`, `seat_f`, `post`, `stalest`, `field_due`, `twist_step`,
    `touch_step`, `waits_backs`, `surety`, `em_step`, `em_opened`,
    `somatic_asked`) into `_quick` C-API, and overlapped `inekf_points` and
    non-seated `borne` with `wbc_gmo_step`; full walk pass 382 -> 330 us
    mean / 403 -> 353 us worst (x2.83/x3.03, under 400 us with every step
    in), Python glue ~8.8-9.0 % of a pass, bit-exact sha1s over walk, bed
    and chair (test_tick, test_ported, test_borne, test_quick,
    test_vectorized, [pace](findings/pace.md)).
44. The orientation page at real time on Renode (`board/src/board_sto.c`,
    `board/src/board_angle.c`, `comms/src/dev_uart.c`,
    `board/emu/Coaxial63100_TIM7.cs`, `Coaxial63100_STO.cs`, `UART_Line.cs`,
    `RS485_Adapter.cs`, `board/native/native.c`, `tools.emu.protocol_frames`):
    replaced the AFE-up idle main-loop spin with a finite non-circular
    TIM7 -> DMAMUX1 -> DMA1_Stream2 -> GPIOA->BSRR burst (512 words at
    200 kHz, 2.56 ms lease renewed each SysTick) plus lazy
    `Coaxial63100_TIM7.cs` and `Board_StoIdle()` WFI, and replaced Renode's
    Nagle-bound `ServerSocketTerminal` with `TCP_NODELAY` batched
    `HostSocket`; orientation page on Renode runs at 1.000x real time
    (100.0 rotation vectors/s, load 1.000) with Clevel 2.855-2.87 V,
    Cinj 3.30 V, +15V7 14.9 V, ~200 k pulses/s and worst_gap 2 375 cycles
    (test_emulator 31/31, test_native 22/22, test_native_body 5/5,
    [emulation](findings/emulation.md)).
45. The papers on the stand-in against the emulator (`drive/src/drive.c`,
    `board/src/board_drive.c`, `board/src/board_thermal.c`,
    `coaxial.acquire.stream`, `coaxial.devices.sensor`,
    `coaxial.control.commission`, `coaxial.node`, `coaxial.rig`,
    `tools.emu.world`, `tools.notebooks`, `tools.dev.bookings`,
    `tools.dev.focus`): scaled BEMF PLL bandwidth smoothly across `[w_lo, w_hi]`
    and clamped `omega_hat` to `2 * vmax / lambda` to eliminate zero-speed stop
    overcurrent trips while keeping polarity recovery on reversed starts;
    isolated model-source thermal mean-square currents from mismatched shunt
    readings and configured world electrical model parameters on `Coaxial`
    nodes; preserved front-end `gain_ppm` span in `gain_mismatch()` and added
    flywheel accel backoff in `flux()`; made `TaskStream.enable()` idempotent
    and `PolledSensor.settled()` wait for `READING`; fixed multi-node
    single-world replication, nested relay booking and worktree-isolated
    notebook execution. All 12 non-`machines` papers run cleanly on both
    stand-in and emulator with matching physics; `notebook_examples/`
    regenerated via `current.py` ([emulation](findings/emulation.md)).
46. The gate under coverage (`tools/dev/cover.py`, `drive/src/drive.c`,
    `machine/rig/live.py`, `machine/rig/gate.py`, `coaxial_mcp/tools.py`,
    `tests/gynoid_kit.py`, `tests/test_wbc_core.py`, `docs/RESULTS.md`,
    `README.md`): passed `--measure` and worktree `PYTHONPATH` from `cover.py`
    and matched skipped-check tallies so every offline suite runs to completion
    under `coverage.py` and `COAXIAL_GCOV=1`; removed the discontinuous
    `omega_hat < w_hi` sign flip in `bemf_error()` that trapped reversed HFI
    starts in a `-w_hi` limit cycle; skipped only the `-O2` loop speed bound in
    `test_wbc_core.py` under unoptimised gcov builds; prevented `Live` silence
    trips during command parsing/status reads and widened `gate.Scope` writer
    shutdown join so queued recordings finish flushing under load; regenerated
    `docs/RESULTS.md` and `README.md` with 0 failures across all offline suites.
47. Head, neck and arm braking/reversal stability (`machine/body/compile.py`,
    `machine/stack/wbc.py`, `machine/law/brace.py`, `machine/law/upright.py`,
    `wbc/inc/wbc_imp.h`, `wbc/inc/wbc_upright.h`, `wbc/src/wbc_brace.c`,
    `wbc/src/wbc_upright.c`, `wbc/test/harness_borne.c`, `tools/cores/brace.py`,
    `tools/cores/upright.py`, `tests/test_wasd.py`): derived Froude-scaled
    `neck_drift_rad_s2` and `arm_brake` once in `compile._loop_gait`; added a
    smooth rational striding neck-drift guard plus contact-preserving full-body
    Newton-Euler inertial cancellation `(tau_s0 + M[neck, :] @ qacc) -
    Ms[neck, :] @ qacc_s` in `brace` and `wbc_brace.c`, and grip-squared
    reversal arm bracing in `upright` and `wbc_upright.c` (arms brace on dry
    reversals, stay free as reaction inertia on ice beside `situations.lisp`'s
    crouch); worst dry forward-to-reverse neck peaks drop from 6.17 deg /
    168 deg/s / 9 852 deg/s^2 (shoulders 392 deg/s) to 0.39 deg / 10.0 deg/s /
    629 deg/s^2 (shoulders 150 deg/s), ice to 0.10 deg / 0.6 deg/s / 76 deg/s^2,
    bit-exact C vs Python and vectorized (`test_wasd` 30/30, `test_errands`
    21/21, `test_floor` 19/19, `test_scenarios` 40/40, `test_chair_seated` 5/5,
    `test_ported` 17/17, `test_borne` 7/7, `test_vectorized` 5/5,
    [jerk](findings/jerk.md)).
48. The autotuner's write (`host/tools/dev/touches.py`,
    `host/tools/dev/touches_machine.py`, `host/tools/sim/gate.py`,
    `host/lisp/humanoid/gait_base.lisp`): scoped `host/lisp/humanoid/` to its
    45 humanoid suites and switched `gate.held()` to run the candidate first
    and re-check `HEAD` only on suites that fail; ran `runtime.py --steps 8
    --write` through convergence, halving past an errands low-chair regression
    at 1.0 and ice/tree regressions at 0.5-0.125 until 0.0625 passed 38/38
    roots, 159/159 bench cases and 45/45 reached suites (0 failures), writing
    `gait_base.lisp` (stand axial stiffness 2985.9375, damping 597.5602, step
    lift 0.9953; [autotuner](findings/autotuner.md)).
49. Branches out of the robot's code (`machine/errors.py`, `machine/moves/leap.py`,
    `machine/senses/situation.py`, `machine/body/reach.py`, `machine/senses/borne.py`,
    `machine/stack/wrench.py`, `machine/stack/wbc.py`, `machine/world/room.py`,
    `machine/way/tour.py`, `machine/process/page.py`, `machine/process/sprung.py`,
    `machine/process/worker.py`, `machine/process/worker_heard.py`,
    `tests/structure_kit.py`, `tests/test_structure.py`): replaced remaining
    `if`/`else`/ternary/comprehension branches across all 20 `LAW` modules and
    the outer loop (`room`, `tour`, `sprung`, `worker` + `worker_heard`) with
    flat dispatch tables, arithmetic, and `errors.require`/`errors.checked`;
    added the AST zero-branch gate across all 20 `LAW` modules in
    `test_structure.py` (`test_structure` 3 607/3 607, `test_wasd` 30/30,
    `test_errands` 21/21, `test_leap` 23/23, `test_scenarios` 40/40,
    `test_wbc_core` 32/32, `test_wrench` 21/21, `test_borne` 7/7, `test_ported`
    17/17, `test_tick` 6/6, `test_quick` 12/12).
50. The robot's law compiled from its Python (`tools/cores/trace.py`,
    `tools/cores/trace_np.py`, `tools/cores/emit.py`, `tools/cores/bodied.py`,
    `machine/law/latent.py`, `machine/law/treads.py`, `machine/law/impedance.py`,
    `machine/law/poise.py`, `machine/law/posed.py`, `machine/law/stride.py`,
    `machine/law/swing.py`, `machine/senses/borne.py`, `machine/law/motion.py`,
    `tools/cores/motion.py`): extended the numpy-to-C11 tracer with `copysign`,
    `remainder`, `rint`/`round`, `tile` and `.ravel()`, added fixed-shape
    bucketed table padding (`latent.BUCKETS`) and branchless tread selection,
    optimized `bodied.Shaped.__call__`, and wired `latent.step`,
    `support.couple` and `impedance.ask` through `tools.cores.bodied` while
    retiring the superseded hand ports (`wbc_law.c`, `wbc_law.h`, `wbc_imp.c`,
    `wbc_latched.c`, `wbc_poses.c`, `wbc_swing.c`, `wbc_floor.c`,
    `wbc_stride.h`, and unused helpers in `wbc_poise.c`/`wbc_stride.c`); all
    three match Python bit for bit and run faster than the hand ports (`couple`
    1.11 vs 2.80 us, `latent` 2.98 vs 3.55 us, `impedance` 8.77 vs 8.97 us;
    `test_compiled` 34/34, `test_wbc_core` 32/32, `test_tick` 6/6,
    `test_vectorized` 5/5, `test_ortho` 34/34, `test_ortho_texts` 27/27,
    `test_structure` 3 607/3 607, `test_wasd` 30/30, `test_errands` 21/21,
    `test_scenarios` 40/40).
51. The crafts' laws compiled from their Python (`machine/aircraft/so3_pack.py`,
    `machine/aircraft/so3_step.py`, `machine/aircraft/wing_step.py`,
    `machine/aircraft/helicopter/step.py`, `machine/aircraft/ornithopter/step.py`,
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
