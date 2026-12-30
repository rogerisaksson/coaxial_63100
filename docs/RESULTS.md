# Results (written by host/tools/dev/cover.py, not by hand)

<!-- coverage -->
Generated at `81f1dadb` by `python host/tools/dev/cover.py --readme`: one
offline run (`host/tools/dev/run_tests.py --offline`), the Python under
coverage.py, the C under gcov. ST's generated code - CubeMX's core/, startup and
cmake/stm32cubemx/, the HAL - is not counted.

| Code | Lines | Covered |
| --- | ---: | ---: |
| **Host**: host/'s Python, the emulation's C | 119424 | **76.3 %** |
| **Target**: the firmware's C, the target-only files uncovered | 10658 | **76.8 %** |

8298 checks in 157 suites: 8298 passed, 0 failed; 9 skipped, a board's.

<details><summary>Each suite, each part</summary>

| Suite | What it holds | Checks | Failed | s |
| --- | --- | ---: | ---: | ---: |
| test_structure.py | Does host/ still hold together? | 3490 | 0 | 80 |
| test_layout.py | The tree keeps its shape: the target briefs its files, emulation stays transparent, counts are measured, notebooks are papers. | 84 | 0 | 21 |
| test_mirrors.py | The host mirrors the firmware: subsystem calls resolve, limits live in one file, the mirrors agree. | 30 | 0 | 24 |
| test_wire_shapes.py | The wire's shapes agree: what each handler writes is what the host reads, field for field. | 16 | 0 | 4 |
| test_wire_requests.py | The wire's requests agree: what the host sends is what each handler reads. | 15 | 0 | 2 |
| test_protocol_doc.py | PROTOCOL.md held to the handlers: every op, every field width. | 15 | 0 | 3 |
| test_atlas.py | The atlas holds the tree on one trunk, the terminal up to the shunts, its ties read off the code. | 42 | 0 | 35 |
| test_ortho_texts.py | Orthokinematics' texts: compiled to rows, non-texts refused, and the robot's law's code branchless. | 27 | 0 | 4 |
| test_metacompiler.py | The static meta-compiler held to itself: one source a number, the same answer twice, similarity. | 37 | 0 | 64 |
| test_metacompiler_crafts.py | The crafts' spec held to its compilers: a craft states its own alone, a wing's numbers its own. | 30 | 0 | 9 |
| test_metacompiler_rig.py | The rig held to the library: what a sheet states is read of its file and stated nowhere else. | 19 | 0 | 34 |
| test_metacompiler_solver.py | The static solver held to its physics: a loop's margin, its bounds and the inertia a drive sees. | 30 | 0 | 3 |
| test_metacompiler_joints.py | The static solver held to a joint's fit: its bushes sized from its loads, a bought unit's drums. | 13 | 0 | 3 |
| test_metacompiler_pack.py | The robot's pack held to its cells: a named cell's figures, its rest curve, its bus under load. | 25 | 0 | 31 |
| test_metacompiler_bus.py | The robot's DC bus held to its harness and board inputs: drop, Z_in(f), regen sharing, pack L. | 15 | 0 | 15 |
| test_modbus_core.py | The portable Modbus core, on this host, with no board and no cable. | 78 | 0 | 4 |
| test_shtp_core.py | SHTP framing and SH-2 decoding, on this host, with no IMU. | 29 | 0 | 2 |
| test_drive_core.py | The control law, on this host, against a motor that exists only here: modes, the current loop, an I/f start, trips, polarity, dead time, moments, the model. | 62 | 0 | 9 |
| test_drive_observer.py | The rotor observer, on this host, against a motor that exists only here: injection, the back-EMF, the handovers between them and the estimate's turns. | 48 | 0 | 8 |
| test_filter_core.py | The anti-alias chain, run for real and judged against the arithmetic. | 43 | 0 | 4 |
| test_thermal_core.py | The thermal envelope, run as the C that will run on the board. | 144 | 0 | 12 |
| test_thermal_app.py | What a board is mounted in: thermal_app.c's network and air as the C lays them, the mirror's the same, each application shedding as its reasons say, the stand-in mounted. | 23 | 0 | 5 |
| test_daq_core.py | The acquisition engine, run as the C that will run on the board. | 59 | 0 | 3 |
| test_board_mem.py | The board's memcpy and memset (board/src/board_mem.c), run as the C the board links in place of newlib-nano's: every alignment of both ends and every length to past four words, against Python's bytes, the guard bytes about the destination untouched. | 2 | 0 | 1 |
| test_boot_core.py | The bootloader's state host as the C that will run, on byte-array flash and RAM. | 60 | 0 | 3 |
| test_boot_client.py | The host's bootloader client and front door against the C core: Boot's shapes, load, open(). | 15 | 0 | 4 |
| test_ctrl_core.py | The board's parts and feedback (ctrl/), stepped beside host/machine/rig/parts.py. | 25 | 0 | 3 |
| test_world_core.py | The world core (world/): the loads a machine's motors turn and its body, against closed forms; a board's heat and its STO chain against their circuits. | 22 | 0 | 10 |
| test_wire.py | The device clients through the firmware's own wire, on this host. | 15 | 0 | 45 |
| test_native.py | The board layer's drive path on this host, in real time: `native://`. | 21 | 0 | 38 |
| test_native_body.py | The robot's full body wired to `native://` STM32H753 boards across five extremity buses. | 4 | 0 | 42 |
| test_native_sysid.py | A drive identified on its native board (coaxial.control.identify): the leg's hip held and swung by the board's own loop, its DAQ's currents and A1335 the rows; J, b and the gravity on its shaft against the world's own. | 4 | 0 | 23 |
| test_emulator.py | The firmware's own image on an emulated MCU, its front end fed from the electronics. | 32 | 0 | 610 |
| test_sensorless.py | The sensorless design arithmetic, and the commissioning against the stand-in. | 136 | 0 | 83 |
| test_broker.py | coaxial.comm.broker: one process owns the port, everything else asks it. | 39 | 0 | 34 |
| test_daq_api.py | The acquisition front door: picking channels, reading them, shaping them. | 83 | 0 | 86 |
| test_controller.py | The controller: feedback loops over float channels, its parts, its panel, its sequencer. | 107 | 0 | 64 |
| test_gynoid.py | Gynoid body on fantasy boards: garments, leg IK, rigs, skeleton and static compiler. | 38 | 0 | 107 |
| test_sight.py | The robot's eyes (`machine.eyes.sight`; its stereo's depth held to the renderer's own in test_gaze): a look round, posed standing, into its map (`machine.eyes.voxels`), its occupied cells against the room's walls and things, the chair, the table and the bed told where they stand by what they afford the robot (`machine.way.affordance`), the bed's turn with it; a way to the chair planned round what the robot knows, clear of it all; the page's picture of the robot's view (`coaxial.graphics.inset`); its way round the lodge's furniture walked through its corners (`machine.way.route`). | 25 | 0 | 69 |
| test_camera.py | The robot's fake camera (`machine.eyes.camera`): a look round on its frames - the renderer's parallax (`sight_eyes.Eyes.shot`) - telling the room's furniture where it stands; the robot's map apart telling the things its map here does, a look later; on its loop under `physics.SIGHT` its things its map's (`vision.LOOKS`); and what its eyes take things for (`machine.eyes.classes`): a house's things by their boxes, its registry's slots keeping it, its picture past its map. | 19 | 0 | 55 |
| test_gaze.py | The robot's gaze and its stereo through it (`machine.eyes.gaze`, `gimbal`, `epipolar`, `squint`): the robot's eyes turned and placed as built - squinted, their pushrods' shares and play, their levers - and as its calibration told the robot them; the stereo's depth held to the renderer's own looking ahead and turned across and down; its squint told from its pictures look by look as its gaze turns and turns back; its front looked round once and its gaze held at rest; a way's places scanned in turn, a place fixed wherever it stands, the robot's gaze let go; its walk to its dock led by its way. | 28 | 0 | 40 |
| test_reach.py | The robot's leg's reach (`machine.body.reach`): its rows the robot's figure's laid anew; what they hold, its stops allow; a place landed stands in MuJoCo, either limb the one code; two feet's gap. | 12 | 0 | 18 |
| test_terms.py | The robot's movements' terms (`machine.body.terms`): its rows the robot's figure's laid anew; a term moves it in MuJoCo as its name says, either limb the one sign; its stops the figure's; what the robot has not is absent; the leg's own IK bends its joints the terms' way. | 6 | 0 | 3 |
| test_gvs.py | Tests for invariant kinematic evaluation and CI guillotine on SO(3). | 25 | 0 | 3 |
| test_replays.py | The robot's runs recorded and replayed: R's rows and the commands beside them; each kept replay (`tests/replays`, `tools/sim/replay.py`) every command at the pass it came at, none ending in a fall. | 9 | 0 | 123 |
| test_scenarios.py | The robot's scenarios that hold (`tools/sim/scenarios.py`): each placed, commanded as a player would, judged by the world; a scenario joins HELD once it meets its goal, docs/TODO.md the rest. | 40 | 0 | 482 |
| test_wbc.py | The robot's whole body as one stack of QPs a step (`machine.stack.wbc`): the solver against its optimality, the robot's stand still on the stack, a nudge held - in a world without buses (`tools/sim/wbc.py`). | 5 | 0 | 39 |
| test_wbc_core.py | The robot's chain and the loop on the static model (wbc/) against MuJoCo and the python stack. | 31 | 0 | 209 |
| test_leap.py | Leap on the stack (`machine.moves.leap`): which soles stand told from one pass - each as it bears, an unloaded one beside one that bears or with the robot at rest; a landing under it within the robot's leg's reach; the loop in C meeting an airborne sole's ask as the python stack does; a hop stood on both; forward leaps from standing and in-stride scaled by hold charge. | 23 | 0 | 143 |
| test_wasd.py | WASD on the robot: the page's keys drive it, and it neither falls nor stumbles on them. | 28 | 0 | 612 |
| test_wrench.py | The robot's step without an active set (`machine.stack.wrench`) in the stack's place (`tools/sim/wbc.py --wrench`): one step standing beside the stack's, a contact bearing it, its stand, a nudge held, a hop. | 21 | 0 | 54 |
| test_chain.py | The robot's closed-chain step (`machine.stack.chain`) in C beside python, one QP within friction. | 10 | 0 | 6 |
| test_qp.py | The stack's dual active set in C beside `machine.stack.qp.solve` on random QPs (tools.cores.qp). | 5 | 0 | 11 |
| test_sysid.py | The robot's body identified of its edge alone (`machine.identify.sysid`, `machine.identify.identified`): the regressor against MuJoCo's inverse dynamics; a campaign on the stand reading its drives' friction and armature and its links; a payload in its hand found; its corrections laid over the robot's law's model and judged on a fresh campaign; a world built 15 % off the figure read back; its rotors and its gearboxes' wind-up and play on the boxed world; hung in a harness. | 39 | 0 | 110 |
| test_sysid_live.py | The robot's identification off the stand, on its law: its model held to its walk on a world off the figure; standing on its insoles, its weight and its moments. | 7 | 0 | 44 |
| test_compiled.py | The robot's numpy compiled to C beside numpy's own (`tools.cores.trace`, `emit`, `held`, `bodied`). | 30 | 0 | 10 |
| test_quick.py | The robot's compiled parts called whole in C (`tools.cores.quick`'s runner, quick_run.c) beside their Python glue - each part of its law walking given twins of its arguments made alike -, and the robot's step asked in C (quick_step.c) beside its Python from the same struct: both ways' results the same trees, types, views and bits at every call. | 12 | 0 | 136 |
| test_tick.py | The robot's C pass (`tools.cores.tick`, `beat`, `world`, `played`) compared bit for bit against its Python twins through bed lie, limp rest, rise, and walk. | 6 | 0 | 153 |
| test_stiction.py | Friction at rest and sliding (`machine.world.stiction`): MuJoCo's contacts' friction rows stuck and sliding. | 15 | 0 | 8 |
| test_vectorized.py | The compiler vectorises the robot's cores as its table says (`tools/cores/vectorized.py`): no loop is lost. | 5 | 0 | 61 |
| test_libm.py | The robot's own elementary functions (machine.libm, wbc_libm.h): one set of bits, under one ulp. | 44 | 0 | 5 |
| test_platform.py | What each machine computes its own way and what every one computes alike: each layer under the robot's arithmetic on seeded work alone, not a step of MuJoCo's. | 55 | 0 | 6 |
| test_placed.py | The robot's processes placed by its host's topology (`machine.process.placed`), on hosts of other shapes than this one. | 18 | 0 | 18 |
| test_depends.py | A new machine's needs written where setup reads them (`tools.dev.depends`), on trees and machines laid here. | 18 | 0 | 18 |
| test_ci.py | What CI left red leads the suites that run first (`tools.dev.ci`): a tail read, the tuple laid, the runner's work told; a job cut at its time says where it was, a suite asks the relay for its emulator, an ask of the machine's ledger reads the machine once and a wide request keeps its turn (`tools.dev.focus`, `tools.dev.ledger`); a job sent its emulator's cores is test_placed's. | 30 | 0 | 24 |
| test_verified.py | A commit told of its tree's whole relays (`tools.dev.verified`): which relay is kept, when one is redder than the gate, which a tree lacks. | 3 | 0 | 1 |
| test_workflow.py | The gate as GitHub runs it, held here: its one workflow's jobs take what they need from outside kept (.github/actions/inputs), the tools pinned (.github/inputs.txt); the runner's image here is of its host job (`tools.dev.linux`); the robot's C built for its target (`tools.cores.build.TARGETS`); its suites split in parts of equal work, every suite once (`tools.dev.machine_detector.parts`); and the last commit each job and the gate whole left green named as the reference (`ci.covered`, `ci.newest`, `ci.whole`, `ci.behind`, `ci.said`). | 27 | 0 | 4 |
| test_container_relay.py | The relay's warm Linux containers sharing this host (`tools.dev.linux_pool`): as many batons as its suites and the room ask, each waiting its turn in the ledger and giving it up when its pool ends; each let go once the relay's jobs have all entered it and no longer need it (`Pool.expect`, `Pool._spare`); and an emulated target's C cores built at this host's own speed, by the cross gcc of the arm64 image's version (`tools.dev.linux_cross`, `build.CROSS`). | 5 | 0 | 4 |
| test_smart.py | Which suites a change reaches (`tools.dev.scope`): the path map's rows, what settles without the model, the tiers a budget buys and what the quarter and the three quarters hold. | 39 | 0 | 1 |
| test_ported.py | The robot's law's parts ported to C by hand beside their python (`tools.cores.surety`, `touch`, `twist`, `wait`, `brace`): each at every pass of its law over PASSES of its walk, on copies of the robot's arrays, bit for bit - its surety field, its touch's filter, its twist's step, the robot's table's waits, its surety's brace on the solve - and each step's time beside its python's; the robot's table's wait while a move plays on its bed's rise as said; its way out of a bed on senses drawn at random; its parts' leaves laid in C as Python lays them (`tools.cores.quick`). | 17 | 0 | 151 |
| test_borne.py | What bears the robot off its soles in C (`tools.cores.borne`, wbc_borne.c) beside its python (`borne.read`, the robot's seat's cone `emancipation.seated`): at every pass of its law lying into a bed from its end and walking, on the robot's arrays, its support, palms and every contact bit for bit - each push turned to the world, its room, its Jacobian and drift MuJoCo's own, the robot's seat's corners -, a read's time beside its python's. | 7 | 0 | 137 |
| test_registry.py | The robot's map's look in C (`tools.cores.registry`, wbc_registry.c) beside its numpy twin (`registry.laid(twin=True)`): looks drawn to take every path - each thing its own slot at once, the loop where two meet one, a full registry's least salient taken, things moving, unseen, pruned, the robot's eyes' frustum or the whole room - and the robot's lodge's own looks walking out of its door, as the robot's process passes them and as its vision apart does (its changed rows restacked alone), every slot's every field and class bit for bit after each; a look's time beside numpy's. | 9 | 0 | 52 |
| test_afford.py | What the robot's things afford it, told anew in C as a look moves them (`tools.cores.afford`, wbc_afford.c), beside its numpy twins (`furniture_boxes.near_twin`, `affordance._covers`): looks drawn with rows crept, turned, renamed or left, each row's nearness bit for bit; boxes' tops drawn under things of every height and turn, each top's clear area bit for bit, its list's too; the robot's lodge's own things, every box's top on either slab and each thing crept in turn; a look's time beside numpy's. | 3 | 0 | 10 |
| test_classes.py | What the robot's eyes take a thing for, in C (`tools.cores.classes`, wbc_classes.c) beside its numpy twin (`classes.of(in_c=False)`): looks drawn to take every path - a floor and its walls, windows, doors and posts making a house with a veranda and a terrace outside it, stairs up a platform, seats with backs and legs under their tops, tables, beds, shelves, materials and classes already, every box turned any way -, and the robot's lodge's own boxes (`world.props()`), every name and every whole bit for bit; a look's time beside numpy's. | 9 | 0 | 14 |
| test_wear.py | The robot's identification on-line, under a load (`machine.identify.wear`): on its walk with its jeans on, a load put in its hand read with no alarm and laid into its law, the filter in its worker and on the page; a knee's friction doubled, a hip's torque an amp down a fifth and a slipped encoder zero named and nothing else, the load still read; on the boxed stand a box's play doubled and a slipped encoder zero named; standing on its insoles, a load on its back read and laid into its law; the hours run and the service left in what it tells; its windows read apart landing as they land here. | 14 | 0 | 61 |
| test_ortho.py | Orthokinematics on the robot: its latent state stepped, rendered on it, on the loop (its texts: test_ortho_texts.py). | 34 | 0 | 123 |
| test_postures.py | The robot's posture as what bears it holds it (`modal.poses`, `modal.seat`; the kernel's `canonical_posture_bundle.lisp`): the seat's chain against its landing, the blend over what bears it, the atlas read, its ask sat on the chair. | 9 | 0 | 22 |
| test_fours.py | The robot's limbs on all fours (`machine.moves.fours`; the kernel's multimodal_*.lisp): the texts read whole, the torus clock locked to each symmetry and turned between them, the fifth limb bearing through its limbs' swing, its legs levelled to its arms on its figure, the truss meeting its weight. | 14 | 0 | 13 |
| test_groundwork.py | The robot's body on the floor (`machine.world.groundwork`; the kernel's floor_groundwork_core.lisp, ground_rolling_and_transitions.lisp, floor_lifecycle_patches.lisp): the texts read whole, the roll's ring and girdles, its roll on a hard floor and out of a mattress's trough, the six ground postures laid on its figure. | 28 | 0 | 3 |
| test_substrate.py | What the robot stands on when it gives (`machine.world.substrate`; the kernel's deformable_substrate_core.lisp, deformable_groundwork_specializers.lisp, deformable_groundwork_patches.lisp): the texts read whole, the work loop's regimes as a contact's damping, the robot's patches' pressures, the tamp's gate, a bed under it still centre, the kip. | 19 | 0 | 4 |
| test_crawl.py | The robot's gaits off its feet (`machine.moves.crawl`; the kernel's terrestrial_multimodal_gaits.lisp, terrestrial_gait_specializers.lisp, terrestrial_locomotion_patches.lisp): the texts read whole, its hinges sideways, both crabs holding it, a sled and its anchors, the four origins on its figure, the supine ratchet on its drives; the degraded scoot and crawl (degraded_scoot_and_crawl_*.lisp) read whole, on the robot's figure, a dead leg of its own and its sleds. | 28 | 0 | 3 |
| test_bedside.py | At a seat's or a bed's edge (`machine.moves.bedside`; the kernel's bedside_*.lisp): the texts read whole, what meets a fixture behind the robot, a stool without a back, the bed's pendulum on its body, its roll held on the bed's line. | 22 | 0 | 5 |
| test_vault.py | Onto and off a stool over the robot's hips (`machine.moves.bedside`; the kernel's overheight_*.lisp): the texts read whole, its dip hung from its fists, the seat's edge and the stool under it, its way down to the floor. | 11 | 0 | 3 |
| test_ballistic.py | Walk to run, a brake, a jump and a leap (`machine.moves.ballistic`; the kernel's ballistic_*.lisp): the texts read whole, their regimes on the robot's leg, its run's stance on its knees, its jumps and leap from its drives, its brake on a floor's friction and its DC link. | 12 | 0 | 4 |
| test_dsp.py | The ortho-DSP suite on the robot's loop (`machine.texts.dsp`, `machine.texts.voicing`): its modules read and evaluated as written, a patch voiced on the robot's walk by its changes, what the robot cannot do refused by name, the runway's dialect read alike, a take converted to a modifier it reads (`tools/sim/identify.py`). | 23 | 0 | 8 |
| test_kernel.py | The dual-domain kernel on the robot's loop (docs/todo/protocol.md): momentum observer against skin. | 19 | 0 | 142 |
| test_shield.py | The kernel's mechanisms out of the robot's scenes (docs/todo/protocol.md): bank, shield, box, probe. | 10 | 0 | 8 |
| test_wayfinder.py | The robot's wayfinder and its map (docs/todo/protocol.md): a gap's width across its way, what its looks told it. | 17 | 0 | 16 |
| test_says.py | The robot's say catalog (`machine.texts.says`): scanned from the sources, served as JSON, nothing registered by hand. | 2 | 0 | 3 |
| test_introspect.py | The robot's loop's layers served live (`machine.process.introspect`): the layouts generated from its code, a pass's snapshot named, a client attached reading them, nothing paid with none attached. | 15 | 0 | 75 |
| test_gate.py | The robot's streams gated (`machine.rig.gate`) as its passes made them: each gated section the same, sample for sample and to the bit, as a harness recording each subsystem where it runs; the robot's triggers held off and re-armed; the gate armed by a client of its telemetry. | 4 | 0 | 32 |
| test_tune.py | The autotuner on the robot's texts: its text read, the robot's texts given, every literal walked, its reach, its step. | 24 | 0 | 79 |
| test_floor.py | The robot's floor: the plane under its soles, its grip as the robot feels it, the situations that cap the robot's rhythm, what it does on it. | 19 | 0 | 88 |
| test_situation.py | The robot's situation read from its sensors (`machine.senses.situation`): its text's bounds and caps, the readings off what it senses, each situation entered unannounced on the world told within a second. | 13 | 0 | 53 |
| test_buses.py | The robot's buses under faults (`machine.senses.edge`, wbc_sil.c, Renode): a burst within its horizon ridden, past it drives off. | 9 | 0 | 51 |
| test_errands.py | The robot's errands on its loop (`worker.session`): a walk and a stop that settles, F to sit and to rise, a scene laid anew and a walk at once. | 21 | 0 | 525 |
| test_docks.py | The robot's docks foreseen on its page (`machine.way.peek`): the lodge bed's long side and its foot. | 5 | 0 | 93 |
| test_chair_seated.py | World-truth chair sitting invariant test: deep seat, hands on thighs, feet passengers, no spasms. | 5 | 0 | 126 |
| test_move_handover.py | Warm move bank, bit-exact atomic latent transitions, and bumpless mode hot-swap verification. | 4 | 0 | 33 |
| test_engrams.py | Bit-exact pre-dock checkpoints, live motor engram hot-swaps, and parallel Monte Carlo combinatorics. | 11 | 0 | 113 |
| test_hotswap.py | LLM-generated core and engram compilation, live hot-swap, and MuJoCo checkpoint/pose reload. | 14 | 0 | 18 |
| test_cyclic.py | The cyclic executive (machine.rig.cyclic): its steps against machine.rig.parts, its cycle on a toy rotor. | 13 | 0 | 2 |
| test_quad.py | The quad's flight: its routine on ideal rotors, its pack, its air. | 26 | 0 | 17 |
| test_quad_pull.py | The quad's action space (machine.aircraft.pull) against the board's law. | 9 | 0 | 6 |
| test_aero_core.py | The frame's core (aero/) through ctypes: its form, its share, its impedance in a vacuum. | 30 | 0 | 10 |
| test_mppi_core.py | The plane's rollouts in C (mppi/) through ctypes and NVRTC: its form, its twin, its plant. | 9 | 0 | 5 |
| test_se3_core.py | The pose's step in C (se3/) through ctypes: its form, its twin, its best pose, what it leaves alone. | 37 | 0 | 16 |
| test_se3_grip.py | The pose's step under friction in C (se3/) through ctypes: its twin, its spring, its cone, what a twist leaves. | 24 | 0 | 10 |
| test_quad_streams.py | Flight intent as text, compiled and flown: `aircraft.aerolisp`, `aircraft.intents`, aero/. | 55 | 0 | 38 |
| test_quad_course.py | The quad's course on ideal rotors: its gates, what stands, drawn, its envelopes. | 21 | 0 | 21 |
| test_sweep.py | The rotorcraft's sweep past the spectator (`machine.aircraft.sweep`): the quad on its core and ideal rotors, the helicopter and the ornithopter in MuJoCo, each through its sweep and home; their routines on the airfield (`grounds.world`). | 6 | 0 | 11 |
| test_boot.py | The master's side of the bootloader against the stand-in (docs/BOOT.md). | 29 | 0 | 20 |
| test_views_terminal.py | The terminal the pages draw on: its rate, its chrome, the CRT, the console, a frame as it rasterises. | 38 | 0 | 120 |
| test_views_front.py | The front page and the loader: every view two frames, the view loop, the marquee, the preload, the readout. | 84 | 0 | 217 |
| test_views_rotor.py | The rotor observer's instruments: its gutters, the SOA, the foot's policy and headrooms. | 53 | 0 | 6 |
| test_views_drawing.py | The motor's drawing in braille: its cells, its teeth, its lines, nothing sheared. | 33 | 0 | 4 |
| test_views_gauges.py | The dials and gauges: the SOA legend, each on its own scale, round on this terminal, the sweep behind the needle. | 39 | 0 | 3 |
| test_views_thermal.py | The thermal observer's page: the board's halftone map, its evidence, its headroom, the legs heating together. | 42 | 0 | 12 |
| test_views_demo.py | The rotor demo on the stand-in, each stage by its physics, and the bead that rides the can. | 24 | 0 | 62 |
| test_views_segments.py | The rotor demo's segments on the stand-in, each started on its own and judged by what it is. | 7 | 0 | 100 |
| test_views_quad.py | The QUAD page on four stand-in boards: its words, its traces and its wind, its flights. | 30 | 0 | 189 |
| test_views_quad_flight.py | The QUAD page's flight on four stand-in boards, no page: its late passes, a wreck, its shell. | 19 | 0 | 53 |
| test_views_flying.py | The crafts' flight run apart (`terminal.views.quad.flying`) and played back on their page. | 14 | 0 | 28 |
| test_helicopter.py | The 3D helicopter and the ornithopter in MuJoCo, and with the aerobat their boards and views. | 20 | 0 | 15 |
| test_aerobat.py | The aerobat on its airfield, its routine and its gate course in wind; every craft's variants flown. | 11 | 0 | 52 |
| test_views_humanoid.py | The HUMANOID page's hands: its mouse on the view, its keys on the robot's loop and on the view. | 36 | 0 | 6 |
| test_views_prompt.py | The robot's prompt on the HUMANOID page: the chat dock its one surface, the local model asked off the page's thread when one is here, the keyword rules when none (`gym.submit_prompt`). | 2 | 0 | 4 |
| test_views_floor.py | The HUMANOID page's floor: its horizons, an externality each; the arrows of its commands. | 23 | 0 | 7 |
| test_views_inset.py | The picture in the viewport's corner: its frame, the robot's eyes' labels, the quad's camera on its gimbal; the atlas's leaves in panels on its viewport. | 29 | 0 | 10 |
| test_views_keys.py | The terminal's one UX (`terminal.ui.bindings`): every page's keys off its rows, the terminal's after them - Esc the front page -; a key acts by the mode it finds - the page's own mode, its row -; the instruments' column folded to its rail at first. | 23 | 0 | 6 |
| test_views_lettering.py | Small lettering on the robot's guards: read where its drive fills the view, else filtered to a tone. | 5 | 0 | 5 |
| test_views_likeness.py | The robot's likeness: a figure's head and clothes on it, garments sewn elsewhere laid on it. | 14 | 0 | 10 |
| test_views_clothes.py | The robot's clothes: nothing of it stands out of them, they do not tear, a hem keeps its place on a shoe. | 28 | 0 | 481 |
| test_views_marks.py | Screens carbon and a hard shell are drawn through; a body beside the figure, its guards' surface. | 12 | 0 | 7 |
| test_views_bared.py | The robot bare of its clothes: carbon tubes, bolted drives, honeycomb guards; held to the pictures. | 18 | 0 | 7 |
| test_views_seat.py | The robot's seat bare of its clothes: a black honeycomb net a side over its hip's roll drive, turning with it. | 3 | 0 | 7 |
| test_views_tube.py | The tube switched on over the shell and off from the last frame (`terminal.ui.tube`). | 7 | 0 | 3 |
| test_views_atlas.py | The atlas's viewport: the child nearest it whichever page of keys holds it; its mirror world's schematic, telling more nearer. | 13 | 0 | 20 |
| test_views_apps.py | The atlas by application: pages' systems, their tree grown, keys in view, a dataflow a system, frames. | 14 | 0 | 19 |
| test_views_grove.py | The applications' tree grown down: a node opened in it grows its subtree as the tree grows, framed. | 8 | 0 | 171 |
| test_views_built.py | The robot's build as sketched: a joint's mount holds its loads, turns its travel and keeps its hose. | 36 | 0 | 1077 |
| test_views_ribbed.py | The printed pieces' generative shapes: walls laid by their loads carry them and draw as a solid. | 20 | 0 | 35 |
| test_views_face.py | The robot's parametric mechanical head and expressive face (`tools.render.face_built`). | 18 | 0 | 246 |
| test_render.py | The 3D engine, stage by stage, against exact expectations. | 141 | 0 | 19 |
| test_ground.py | The landscape behind the board (coaxial.graphics.ground): the floor laid at once. | 21 | 0 | 23 |
| test_paint.py | The face painted at once (coaxial.graphics.paint, strokes): cell for cell, glyph and tone, what the reference passes (`wireframe._paint`) paint one cell at a time; the shadow it casts, the meshes under it, the easel it is drawn on and kept for its page. | 15 | 0 | 19 |
| test_ollama_tools.py | The tool surface: schemas, arguments, which tool answers what. | 219 | 0 | 11 |
| test_ollama_runner.py | The plan runner, the sandbox, and the test tooling itself. | 185 | 0 | 18 |
| test_ollama_prompt.py | SYSTEM, the per-turn hints, and what the model is told. | 114 | 0 | 4 |
| test_ollama_link.py | The serial link: ports, probing, diagnosis, recovery. | 114 | 0 | 8 |
| test_ollama_render.py | How a result reaches the screen: columns, blocks, clipping. | 32 | 0 | 3 |
| test_ollama_bus.py | Nodes, segments, unit ids, broadcast. | 28 | 0 | 4 |
| test_ollama_board.py | The board, its channels, its pins, the AFE. | 28 | 0 | 5 |
| test_ollama_reply.py | What an answer means: retypes, blank answers, nudges. | 23 | 0 | 3 |
| test_ollama_language.py | The session language, its lock, and the phrase table. | 12 | 0 | 3 |
| test_mcp.py | End-to-end test of the MCP server, plus a token accounting. | 59 | 0 | 67 |
| test_simulated.py | coaxial.simulated: a board that was never plugged in. | 257 | 0 | 31 |

| Host | Lines | Covered | Run by |
| --- | ---: | ---: | --- |
| board/fake | 580 | 69.8 % | the emulation |
| board/native | 759 | 94.9 % | the emulation |
| world | 1923 | 86.3 % | the emulation |
| coaxial | 20251 | 89.2 % | the suites |
| coaxial_mcp | 823 | 89.7 % | the suites |
| coaxial_ollama | 2900 | 80.7 % | the suites |
| machine | 31948 | 91.4 % | the suites |
| motor | 162 | 95.1 % | the suites |
| terminal | 11086 | 84.3 % | the suites |
| testline | 63 | 46.0 % | the suites |
| tools/bench | 1141 | 5.4 % | a board |
| tools/cores | 9627 | 86.8 % | the core suites |
| tools/dev | 6661 | 53.7 % | the gate and by hand |
| tools/emu | 883 | 68.1 % | the emulator suite |
| tools/notebooks | 464 | 50.0 % | the papers, as notebooks |
| tools/render | 16354 | 65.9 % | by hand |
| tools/sim | 12841 | 36.5 % | by hand |
| tools/target | 533 | 25.3 % | a board |
| tools/thermal | 425 | 0.0 % | a board |

| Target | Lines | Covered |
| --- | ---: | ---: |
| board/src | 3277 | 69.3 % |
| boot | 778 | 59.5 % |
| comms | 2766 | 64.6 % |
| ctrl | 291 | 95.2 % |
| daq | 523 | 97.3 % |
| drive | 1149 | 98.4 % |
| filter | 102 | 85.3 % |
| modbus | 484 | 93.2 % |
| shtp | 68 | 94.1 % |
| thermal | 1220 | 93.6 % |

Built for the target only, none of their lines run here (the bench's conformance
suite is theirs): `board/src/board_boot.c`, `board/src/board_clock.c`,
`board/src/board_console.c`, `board/src/board_flash.c`,
`board/src/board_selftest.c`, `boot/src/boot_main.c`, `comms/src/cmd_wbc.c`,
`comms/src/console.c`, `comms/src/dev_uart.c`, `comms/src/link_report.c`,
`comms/src/say.c`, `comms/src/testrig.c`.

</details>
<!-- /coverage -->
