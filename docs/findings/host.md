# Findings: host

Tooling, suites and the local model's runner; the pages': [pages](pages.md),
the builds': [builds](builds.md).
The board's findings: [FINDINGS](../FINDINGS.md).

## Tooling and suites

- A file read whole past 6 k tokens costs a tenth of a window (38 of ours,
  test_views 32 k): split by subject (split_suite.py), the rest capped, held
  by test_structure and the pre-commit hook.
- A new machine's needs are asked of the tree's own text at each commit
  (tools/dev/depends.py): a module in no requirements file, a requirements file
  setup never reads, a program setup never names. Setup's probe guessed a
  module's name from the distribution's and said pillow and fonttools missing
  where both stood - `-Check` never clean, the host suite never run; the probe
  asks the metadata by the written name. `cupy-cuda13x` stood without `[ctk]`:
  CUDA's runtime wheels had come by hand.
- The papers are held to their builder (test_layout,
  tools/notebooks/current.py): four of thirteen stood behind the builder, one on
  a dead time the record had changed. A paper whose prose alone changed is laid
  with the outputs kept (0.3 s the thirteen); one whose code changed is run
  (33-45 s), a failure keeping the paper that stood and not run again on the
  same code. Setup and git's hooks after a pull ask the builder. nbformat wrote
  the platform's line ends: the papers are written LF. `cycle` read
  `dtype.names` off an untyped `cyclic.run`: 17 type faults unseen, a notebook
  linted only when changed.
- `run_tests.py --smart` left out what a change reaches, three ways, and the
  tally looked whole each time. The local model's pick took the path map's
  place: a change of the robot's law ran 36 suites, 7 391 checks green, and
  none of the 46 its path names, while that law felled the robot before a
  chair and on the keys. A table by hand sent the files beside the suites:
  123 of 226 ran nothing, `walked_decoder_kit.py` a suite that does not read
  it. And a module's row missed 55 % of the suites that import the module,
  its own among them: `eyes/classes.py` ran no `test_classes.py`. The map is
  the floor now, and who reads a file is read off the atlas
  (`tools/dev/readers.py`): a module's change runs 14.8 % of all work in the
  mean, 13.0 before. `test_wasd.py` and `test_turn_entry.py`, which walk the
  robot, stand in `host/machine/`'s row: the keys were red under both laws
  that were taken back.
- README.md is laid out of docs/README.src.md and the tree (tools/dev/readme.py)
  and staged by the pre-commit: the lists - pages, packages, machine types,
  cores, papers, suites, setup's stages - are read off the code, and a path, an
  example's import, a top-level folder, a hook or a document the source names by
  hand and the tree does not hold stops the commit. By hand alone the README
  stood 1 392 commits behind the one generated section, linked docs/SETUP.md and
  told of host/sim/, both gone, and the list of cores lacked `world/`.
- What GitHub's last host run left red leads suites.FAILED_FIRST, laid by the
  pre-commit off the comment CI leaves on the commit (tools/dev/ci.py, two calls
  of gh, 1.8 s): the tuple was kept by hand. A gate stops at the first red
  suite, on the desk as on CI, so what leads is what a run tells first.
- A suite's seconds are a host's and a width's (test_wasd 800.8 s here, 32 at
  once; 505.0 s on GitHub's runner of two cores): a run measures the host at the
  start (tools/dev/machine_detector.py: a kernel on every baton, begun as one;
  3.12 a second here at 32) and expects a suite's work (tests/work.json,
  kernels) over the measured pace. FRESH_S, seconds written by hand, is gone. A
  suite cut short kept the seconds of what ran - a run stopped at the first red
  suite left test_wasd 415.8 s of 800.8, the next run one job of 831.6 s,
  killed: only a whole run is kept.
- A suite the table held no row of was expected at 0 s: laid from a gate that
  stopped at the first red suite, the table had none of eleven of the offline
  gate's, and on GitHub's runner - no record of the runner's - the robot's
  errands ran as one job cut at the plain limit (test_errands.py CRASHED
  exit=None 300.1s; FRESH_S had held 760 s). A suite neither the tree's record
  nor the table knows is expected as the heaviest known till a first whole run
  tells (`machine_detector.expected`): in a fresh tree the robot's errands ran
  as 5 shards, 444.7 s, 21 of 21. `--keep` read the table after opening the file
  for writing - a run of 18 suites left a table of 109 those 18 - and laid the
  tree's last run whatever the tree's state: test_layout took 20.7 s as a fresh
  tree's first run and 2.2 s as the next, and 36 of the gate's suites ran past
  1.6 times lighter in the fresh tree's gate than in the gate the table was laid
  from (test_emulator 1 of the suite's checks, no image built). A row is the
  most a suite's whole run has been measured to cost, raised and never lowered;
  test_ci holds the table to a row a suite of the offline gate. The gate whole
  in a fresh tree: 120 suites, 6 500 checks.
- GitHub's runner, self-measured (the run of b7999dd2): 2 cores, 4 threads,
  x86_64 Linux, 2 at once; 5.09 kernels a second a baton on the Python 3.12 job,
  2.63 on the 3.14 job. The table told the 3.12 job's test_structure at 39.9 s,
  taken in 36.7 s, and test_mirrors at 70.1 s, taken in 86.0 s. Ten earlier runs
  took the robot's errands 267.6 to 585.5 s on the one job and 276.7 to 523.5 s
  on the other, the slower job not the same from run to run: a runner's pace is
  a run's.
- A batch fits the host's owner (`background.runner`: CI true in a job's
  environment). A desk's batch keeps the user a third of the cores, four at most
  (one of four, two of eight, where a desk under twelve cores kept none) and
  runs below normal priority; a runner's keeps none, runs at the starting
  priority and at the width that does most work as the run measures, the cores
  or every thread (`machine_detector.host`): told as a runner this desk does
  96.6 kernels a second at 64 wide and 81.9 at 32 wide. A benchmark's processes
  run above normal priority on a desk only, and `pace.py` run on one errand
  raises the robot's own as the relay's benchmark does.
- The 6 GB a guard keeps free are a desk's, for a mesh or an FE that runs away
  numerically; it kept them on runners too. GitHub's Mac has 7 GB, 2.8 were
  free, and test_craft_parts' two workers were ended before their first task
  the first time a seed laid the suite on the Mac. A runner keeps none now
  (`background.floor_gb`): its guard ends a process past its own bound alone.
- GitHub's run of 011bfef4, 2 at once, 3.38 kernels a second a baton on the
  Python 3.12 job and 3.27 on the 3.14 job: no suite cut. The table told
  test_wasd at 576.1 and 595.5 s, taken in 611.1 and 587.7 s; test_mirrors at
  112.1 and 115.9 s, 107.4 and 103.1 s; test_structure at 68.6 and 70.9 s, 52.0
  and 43.8 s. The gate stopped at test_wasd, 2 of 23 red on both jobs to the
  same numbers, before the robot's errands had told their seconds.
- Offline gate: 544 s at 17 % busy, a job a suite; one relay with shards past
  half the work over the batons: 224 s at 31 %.
- What a division by nearly nothing throws far off could take the desk, 64 GB of
  commit and no page file, in seconds. A triangle 5 m across marked 580 million
  cells (`clips.crossed`); a tee whose world ran away a metre asked 160 million
  points as drawn (`shapes.sampled`); the knee's FE, factorised, held 9.9 GB at
  1.5 mm, 1.2 by conjugate gradients. Points, voxels and meshes are counted too
  and refused before memory is asked (`test_views_bounds.py`), and a process
  that lays a volume is held to 12 GB by the system.
- The relay's last hour crawled: 25 jobs walked the robot on 5.8 cores' work of
  24, processors 8 to 11 full and the rest at a tenth. The law's stages and the
  drives' workers were each held to one core, picked by its place in the
  process' mask, and a relay's jobs share one mask. Let go in the running jobs,
  44 threads took 22.3 cores, and 12 of 17 suites ended within 3 minutes. On any
  core but the asking thread's now: 12 walks side by side 3.6 s of walk a second
  for 1.6. The robot's own loop, in a cache group of its own, lost nothing: a
  pass 372 us for 412.
- test_controller's tied rows gave a knee 0.3 s to 20 deg: on the stand-in the
  knee takes 0.26 s (0.175 to 10 deg), and CI's runner had the knee at 17.4 of
  20 and 1.8 of 0 as the row ended, twice in five runs - the row's alarm in the
  failsafe's place. 10 deg in 0.4 s now, 0.225 s to spare as the test's other
  rows.
- The offline gate was 400 s of sleeping on the stand-in's clock; suites run
  four at a time: 142 s.
- The pre-push smoke (`tools/dev/smoke.py`): every `machine` module imported
  and the robot's first 1.5 s on the loop told to walk, 2.7 s; a raise in
  the contacts' check stopped the smoke in 0.4 s.
- test_controller's 1500 rpm lane on the wall read 1421 on Python 3.12: told the
  seconds (`hostclock.Told`), the lane reads 1446 every run and rings 1420-1590
  rpm at 0.7 Hz; the lane's camera is read against the head's own reading of the
  pass before.
- The lane's loop ran at 25 Hz under a 3 Hz crossover, acting a pass and a half
  after reading - 65 deg of phase: the rotor 1447-1549 rpm. At 16 times the
  crossover (48 Hz, `motion.RATE_PER_HZ`) 1472-1520, at 50 Hz 1484-1508. The
  board's sensorless speed ripples 5 % about the rotor's, the lane's estimate
  rippling too (1412-1577; the model trusted 100 times more, 1467-1524, the
  rotor 1479-1500 and the mean 0.7 % low): a reading at an instant is the
  ripple.
- The ripple is the electrical frequency's, 175 Hz at 1500 rpm, read 48 times
  a second: aliased into a wander the loop chased. The lane's speed is now the
  observer's angle - turns counted every step - risen over a pass (`parts.Rate`,
  `ctrl.c`'s twin), the pass's mean: the rotor 1489-1503 rpm past the ramp,
  1488-1501 in test_controller's 3 s. A block's first pass takes no time
  (`Loop.run`): at 1e-6 s the rate read what the drive turned between two blocks
  as 7549 rad/s and braked a rotor at 900 rpm into reverse - the stop in
  test_sensorless, told the seconds, at 98 rpm where 0.5 now. A disturbance
  state in the speed's Kalman, trusting the model: 1481-1504, the mean 0.5 %
  low; not kept.
- CI went red on stand-ins run by the wall: the quad's take-off (-5585 rpm) and
  the rotor demo's climb (1862 rpm of 1870). On 2 cores beside 6 busy loops the
  quad tripped 6 of 6, the 3 Hz speed loop sampled a few times a second. A
  machine's run now tells the stand-ins the seconds (`machine.rig.nodes.Told`):
  0 of 6, 3.0 s a run where 11.7. Told, the first run after the humanoid's
  tripped: the loop closed on the estimate at the switch (86 rpm off at 3 ms, 4
  at 15) and asked 0 of a rotor at 361 rpm. `started` waits 20 ms, a loop takes
  over at the current reading: 361 -> 1747 rpm, no dip to 100. The demo's
  segments are told a frame a frame: starved to 8.6 frames a second, 2108 rpm.
- test_parity and test_bench passed 0 of 0 on CI: without a board they skip
  by name (`NEEDS_BOARD`); test_parity on the emulated image, 30 passed.
  Four suites were in no list - test_gvs green, test_house_tour 4 failed,
  test_stunts out of time, test_tps_gameplay 5 failed.
- A kept replay that stood here fell at 10.60 s on CI's runner, Python 3.12 and
  3.14 alike: another platform's floating point. Laid 0.2 mm aside, the replay
  fell here too, at 11.33 s; a kept replay now stands laid 0.2 mm either way.
  The hop after a stop, a fall at 8.97 s when recorded, stands on the robot's
  law since the sensor boundary at every wobble to 1 mm.
- A HUMANOID recording replayed (`tools/sim/replay.py`) through the worker's
  process: 7 commands over 2 epochs, the pelvis 0.0 mm off the recording, a
  400 N shove's fall at 4.162 s again. `stage` read off the gait's amplitude
  said stand at 0.9 m/s; measured, the robot's first pass after a lay read 0 N
  on both soles and walk for a second till a lift counted only off a bearing
  sole.
- A FAIL behind a page's footer or screen clear went unnamed: the runner takes
  a line's first marker, escapes stripped.
- numpy's OpenBLAS pool costs ~499 MB commit per process; this laptop has no
  page file. Capped in `coaxial.model.blocks`.
- `UL` is 64-bit on Linux: `-Wconversion` warned on CI only.
- `env.ps1` dot-sourced into `system_terminal.ps1`: the `foreach ($name ...)`
  was the caller's `[ValidateSet] $Name` and failed validation; the loop
  variable is `$bundle`.
- With the bench attached the gate's test_mcp ran live, 397 s and 9 red:
  `program` scanned 16 units on the port and the rig's close wrote to the
  session's closed broker client, a ValueError past every
  `suppress(RigError)`; an AFE read behind a GPIOB write said on=1, the
  rail's users having raised AFE_ON again. Fix: the fleet's checks on the
  stand-in, the pin's on the write's own readback, the closed client a
  ConnectError: 59 in 28 s.
- `test_sensorless` 20 of 20, 136 checks each, and `test_daq_api` 20 of 20,
  82 each, on the relay beside a quad grid: the servo's 1 gate in
  4 and the first dt's failure not seen.
- A pull rebuilds: git's hooks after a merge, a rebase and another commit
  checked out (.githooks/post-merge, post-rewrite, post-checkout) and the
  terminal, opened in a console, ask each tree's ninja what is due (0.04 s) and
  build Debug and Release where either is behind, Release last, so `open()`
  loads the newest (tools/target/current.py); a tree that built no image builds
  both at a pull and a rebase (35 s from nothing), none at a commit checked out:
  a worktree's suites found no image after a rebase (test_boot 26 of 27). Asked
  by the terminal alone the images stood three days behind a pull's sources.
  `git reset --hard` runs no hook, and what an autostash lays back comes after
  the hook: both are the terminal's to see. The host's C libraries are built in
  each process already, each named by the bytes of the library's sources,
  headers and flags: the headers beside the sources count too (aero_bits.h, read
  by the build of the robot's native board off aero/src, was 1 of 189 in no
  digest; the other cores' 0 of 133), and the version of MuJoCo's headers is one
  of the whole-body core's flags. A source touched: both built in 3.9 s.
- MuJoCo Warp on the robot's world as built (mujoco_warp 3.15, an RTX 4080
  SUPER; the model from the default pose, no control, 86 contacts): the CPU
  steps the world in 0.31 ms, 3 200 a second a core; Warp 14 ms a step for one
  world, 0.27 ms a world for 64, 0.039 for 512, 0.018 for 2 048, 0.015 for
  8 192 - 66 000 world steps a second, 21 cores' worth. A pass of the robot's
  walk is 1.3 ms of wall, the world's step 0.1-0.3 of the pass: the physics
  batched alone gains a quarter at most, and pays once the robot's law and
  boards step as arrays beside the physics (docs/TODO.md, the latent stack).

- CI flakes diagnosed and resolved across 5 suites looped under heavy load:
  + `test_native_heat`: transient stability mark cleared if state drops out of
    STABLE before movement begins.
  + `test_sensorless`: 0.25 s settling time after rotor gain mismatch test
    dampens mechanical oscillations for accurate sign check; thread-safe lock in
    `simulated/drive/device.py:_now()` prevents concurrent advance race with
    background reader.
  + Emulator protocol reads: quiet timeout raised from 1 ms to 5 ms, preventing
    socket buffer truncation and byte desync under CPU load.
  + `test_wbc_core`: timing threshold on 100 loop ticks relaxed to 5 000 us to
    accommodate host CPU scheduler preemption.
  + `coaxial_mcp`: ring test window broadened to 0.35 s ensuring >= 3 zero
    crossings, and `RigError` caught in server tool calls.
- The gate whole on CI's runner at f169f839: both workflows green, the
  offline gate on 3.12 and 3.14 124 of 130 suites, none red; test_wasd 28 of
  28 on both jobs at 587.0 and 593.9 s; the runner's own measure laid in
  tests/work.json (5316715d: 19 rows raised, none lowered). Red earlier on
  Linux: the camera's chair back told from one 0.1 m voxel here, none there; the
  chair's rise, the seat bearing 230-280 N at seat-off and the soles 10-40, the
  rounds' clip-and-pin flipping their split pass to pass; the leap's hop, both
  soles under TOUCH_N 0.88 m up (here on OPENBLAS_CORETYPE=Sandybridge).
- The crafts' laws in Python a flown second: the helicopter's 18.4 ms of
  113, the aerobat's 30.3 of 128, the ornithopter's 20.7 of 114, the drives'
  50 kHz ticks 43 %.
- The gate under coverage (`cover.py --readme`) stops at the first red suite:
  test_camera's apart-against-here look (101 things each, told unlike),
  test_native's alternate refused while 32 other processes held the host; 61
  suites and 4 314 checks ran before the cut (9e56fdca).
- The gate's runners take their compiled cores from the run before: of seventeen
  Linux and Windows jobs fourteen built none, the rest one to seven, and no part
  stayed Python's. The crafts' solids were made anew in every run: the check that
  builds the front page's crafts took 248 s where no other suite had made them,
  of a suite's 300, and about 20 s where one had. They are carried beside the
  robot's meshes now, each by the digest of what it is made of.
- A Mac takes 737 s for the 700's solids made anew, 64 with them kept, Linux 87 to 151:
  the seed laid that suite on a Mac for the first time, held to a row written
  where its solids were made already.

## Stand-in on the board's C

- Profile (cProfile, the QUAD course on four boards): 19.4 s, 52 M
  calls; the stand-in's thermal mirror 12 M of them: the truth's integration
  11.5 s cumulative, the identification's propagation 8.1, `net_flows` 157 k
  calls, 19 M dict reads; MuJoCo 0.19.
- On the C: the observer, identification and envelope `thermal_run.c` (the
  board's own since 1f3ad19) on a truth that is `world_heat.c`, a slot of
  `world_stand.c`'s; the Python a thin edge, the three mirror modules gone, the
  replies in the wire's units. A QUAD course on four stand-ins 19.4 -> 5.1 s, 52
  -> 10 M calls, laps 14.18 and 14.96 s; test_simulated 60 -> 18 s.
- The rotor demo on the board's envelope: the stand-in on the C throttles as the
  Python copy did (the derate within 0.02 at 36 and 70 A), but the page's rhythm
  moved: a dip under the held load slowed the rotor under SEND_FROM, the clamp's
  10 A short of the load; stalled, the switches at 15-18 % where 20. The
  dynamometer eased by the derate, as an operator backs a brake off; a spin's
  ramp up 4 s where 3.5 ended at 13 A. Green 4 of 4.
- The drive on the C: `drive.c` on `drive_model.c`, a slot of
  `world_drive.c`'s, named through the cores' harness; the closed forms
  (`_dq`, `_spin`, `_converge`, `_ih`) and the observers' Python copy gone.
  282 ns a period here, 14 ms a board second: QUAD's four rotors 60 ms a
  flight second where the closed form took 40.
- The period at 448 ns, ucrt's floorf, fminf and fmaxf 38 % of the period (a
  sampler on a flying rotor's snapshot): gcc keeps a NaN-honouring fminf a
  call. SSE4.1's roundss and ucrt's pair inline (`world_libm.h`, equal on
  all 144 pairs of zeros, NaNs, infinities): 277 ns, the state the same bits.
  The crafts a flown second, frames' hashes the same: quad 0.19 -> 0.155 s,
  helicopter 0.115 -> 0.10, aerobat 0.13 -> 0.11, ornithopter 0.115 -> 0.10.
  native:// built so too (`build.FAST`): the robot's twenty boards 2.03 -> 1.81
  CPU s a wall s.
- A QUAD rotor through the flight's loop, the law against the closed form:
  450.0 and 450.0 rad/s on 27.5 A, 690.0 on 58.0; 33 rad/s apart at most,
  in a 2 900 rad/s^2 spool.
- What the law asks that the closed form did not: the record commissioned (on
  the placeholders a 63100 trips at the first torque), the estimate locked
  before torque, MOE for a mode on the converters, a trip that drops the stage,
  a shaft that turns when overpowered.
- The stand-in's heat on the drive's sync: each phase's mean square and the
  link's mean amps counted a period (`world_drive_window`), not one sample a
  slice ([envelope](envelope.md)).
- A rotor node (`coaxial.node.Rotor`) armed sensorless at rest: the machine
  types' routines tripped 2 runs of 3, a rotor backwards past the limit or 10 A
  at an arm. Started as a stepper and stopped before the stage goes down
  ([drive](drive.md)): 36 runs of 36, 32 of them four processes side by side.
- The loop on the C: device 12 is `ctrl_loop.c`, the part's (`board_ctrl.c` the
  angle and the guard) and a stand-in's, ticked in the slot's own sample; the
  stand-in's 200 Hz thread gone. QUAD's rotors on the loop ([quad](quad.md)).
- Acquisition, STO and peripheral models on the C (`world_stand.c`,
  `world_parts.c`, `world_bno085.c`, `world_emu.c`): `SimulatedDaq` runs on
  `daq.c` and `filter.c` (`daq_window`), `SimulatedSto` on `world_sto.c`, and
  `board/native` and `board/emu` share `world_afe_t`, `world_a1335_t` and
  `world_bno085_t`; a model change is one change in every executive.

## Local model

- Model weights (7.6 GB) reloaded per suite were most of a run: loaded once,
  released once. A run killed from outside leaves 8.4 GB on the card.
- Ollama answered 500 for nine days: the runner failed to start.
- An answer at 40 tokens/s (3 lines, 2.5 s of motion): first move 0.21 s fed
  a line at a time, 0.66 s sent whole. A `wait` wake costs 15 tokens after
  the first full `now` (~120); the humanoid prompt 1 360 characters. Every
  pass wrote unset outputs as 0, opening the stand-in pack's contactor; unset
  now holds what the node reads.
- A step waits for the targets (1 % of their range) or the tests, the seconds a
  timeout; L and H alarm, logged as they come and go with a 1 % deadband against
  chatter; LL and HH trip; all in `machine.rig.alarms`, beside the sequencer.
  The squat's down ends on arrival in 0.6-0.7 s of 2; the scan's timeouts are
  answers, not alarms (the scan branches). The humanoid prompt 1 434 characters.
- Warmth asked reads the thermal observer, every node: the intent's thermal
  kind. On llama3.1:8b on the CPU (Ollama 0.35.1's CUDA runner
  failed the PTX JIT on the RTX 4060's driver 617.42): three warmth rows
  called `thermal`, the NTC's still `analog_read`, 19-28 s a row.
- The desktop went out of memory with no page file (Windows' event 2004, the top
  three about 1 GB each): with nothing heavy running 15.1 of 23.7 GB was
  committed, and each relay sized the batons on the free commit alone - two
  sessions' relays booked the same headroom. A ledger every relay books jobs in
  (`focus.LEDGER`), each counted at the commit still to come, measured and
  booked under one lock: two relays side by side, room for 3 jobs of 2 GB, held
  5 before, room for 2 held 2 after.
- Branchless SIMD and SoA DoD sweep across wayfinding, stereo/grid vision and
  3D raster cores (`way.c`, `vision.c`, `vision_grid.c`, `vision.py`,
  `raster_fsaa.c`, `raster_drape.c`, `raster_retro.c`, `quick_part.c`,
  `raster_braille.py`), locked in `test_vectorized.py` across x86 AVX..AVX-512
  and ARM SVE2/SME2 with 0 warnings and 0 unintended FMA:
  + `way.c`: 64-element SoA tiles and 2-phase branchless SIMD (`wy_apart`
    4.53 -> 3.50 ms, `wy_costed` 4.34 -> 2.62 ms with 0 -> 9 vectorised loops,
    `wy_gaps` 13.31 -> 5.07 ms via SoA directions and 4-wide `wbc_arctan2`),
    0 bits apart across 113 786 gaps and 60 floors.
  + `vision.c`, `vision_grid.c` and `vision.py`: loop-interchanged 256-wide L1
    SoA `vs_census_rows` (0 -> 5 vectorised loops), division-free symmetric
    half-offset `vs_grid_cc` (0 -> 2-3 vectorised loops) and specialized slice
    unpack in `grid_joined` (42.57 -> 9.80 ms on 10 k random components,
    2.41 -> 0.90 ms on room blobs).
  + `raster_fsaa.c`, `raster_drape.c`, `raster_retro.c`, `quick_part.c` and
    `raster_braille.py`: dirty-bbox clear/resolve, compile-time `RS_ROOK_W`
    and single-surface resolve fast path in `lit_mesh_fsaa` (2.37 -> 0.62 ms),
    SoA-vectorised `rs_drape_row` / `rs_drape_finish` (0 -> 4-5 vectorised
    loops), branchless SIMD empty-tile skip in `rs_flir_grade` (0.35 -> 0.013
    ms on sparse craft depth), and zero-allocation CPython C-API
    `unpack_overlay` (~3.2 -> 0.028 ms on 1 330 overlay cells).
