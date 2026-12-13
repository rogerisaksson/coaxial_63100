# Architecture: Robotics

The executive any robot here runs on, and the robot round the loop
([planners](planners.md)): the build, the world, the senses, the run, the
identification. The robot's figure: [kinematics](kinematics.md); the drives:
[drivetrain](drivetrain.md); the eyes and the way among things:
[eyes](eyes.md). Findings by subject: [FINDINGS](../FINDINGS.md#subjects).

## The executive

`machine/rig/` (and `machine/errors`): any board family, no import of one.

| Module | Is |
| --- | --- |
| rig/roles | Input, Stream, Output, Controller; Part: Filter, Estimator, Regulator |
| errors | the library's exceptions |
| rig/controller | a Loop of Feedbacks over float channels |
| rig/cyclic | the controller's pass data-oriented: a frame, the parts as steps over rows, one edge |
| rig/parts, panel, wiring | the parts, the panel, the wiring |
| rig/ansi | the palette |
| rig/sequencer | lines or tables: a step waits for targets or tests, the step's time a timeout; jumps, routines; check, summary |
| rig/alarms | L H logged; LL HH and stop() trip; the sequencer's hooks |
| rig/nodes | Node, Nodes, FAMILIES |
| rig/machine | Machine, Actuator, fit; node_hz: a feedback the node runs, the host forwarding |
| rig/modes | where a machine's boards run: the hardware, a stand-in, the boards' images emulated, or none; the tiers the robot's page affords in real time by the machine's cores (`TIERS`, `chosen`), the page's BUSES box saying which tier runs and with what headroom |
| rig/routines | types: a body of subsystems, a bus each |
| rig/live | fed a line at a time, a buffer, woken with a line, a failsafe |
| rig/simulated | pack, camera |
| rig/virtual | VIRTUAL: a type's joints where told, no board |
| rig/dynamic | a body with mass as a Machine's nodes: a drive a joint, the pelvis's pose (`machine.world.physics`) |
| rig/streams | the streams of the robot's subsystems, each on a separate clock: what a gate records of the robot |
| rig/gate | the robot's streams gated to a file as a scope acquires: a trigger, the windows around the trigger, re-armed |

## The robot

| Module | Is |
| --- | --- |
| body/build | the build as made: the chassis' tubes, the guards and the shells, what they hold, the drives where they sit |
| body/guards | the guards as built: foam slabs on the limbs and the trunk on steel struts off the tubes - the masses and the boxes the floor and the robot's own segments meet |
| body/gait | the gait numbers of the robot's build: each derived on the build, Froude-similar on another's leg and mass |
| body/capsules | the kernel's 18 capsules by name and pair on the robot's skin, the clearances in closed form and their log-sum-exp, each pair's and each capsule's evading joints (the text's barriers' and synergies') |
| body/bemf | the torque bounds of the robot's drives under back-EMF: the kernel's quadrant law on the DC link's volts, the bounds of the boards' current loops |
| body/dclink | the robot's DC link: the packs and the boards' capacitance under the drives' power, the boards' d-axis bleed past the text's onset |
| world/physics | DYNAMIC: the figure in MuJoCo, a drive a joint |
| world/room | the robot's glazed mountain lodge: timber walls, a glass gable holding the door, a roof under snow, a deck with a glass rail and a stone terrace a step up, a loft stair; the furniture, a lamp |
| world/floor | the slab, a sill, a patch, a rug, a stair, bricks, a board; a scene's lay (`lay`), the robot's grounds the lodge's deck and stairs among them |
| world/chair | a chair's body as parked by the floor: the seat at a height, the back, the four legs |
| world/loose | the room's loose things: free bodies on the floor, held there by their feet's grip alone |
| world/harness | the robot's harness: the pelvis hung as found by springs on place and turn, and the load cell |
| world/steps | the world's steps between MuJoCo's in C, where nothing else is asked of them (`tools.cores.world`) |
| world/passing | the world's pass in C laid once (wbc_pass.c): the struct pointed at the robot's arrays and MuJoCo's |
| world/struck | what of the robot touches anything else, the world's truth: what struck, how hard, how fast |
| world/referee | the robot's fall judged, the referee's: what of the robot touches the ground, beside the robot's law and no part of the law |
| senses/edge | the one reader of the world for the robot's law - IMU, encoders, sole loads, a skin a segment, insoles - and the one writer of the drives |
| senses/estimate | the pelvis's place and speed of what the robot measures: the IMU carried, drawn to the bearing insoles; how fast they slide |
| senses/inekf | the robot's pelvis by a right-invariant EKF on SE_2+3(3) beside the estimate: the IMU's pass means, the soles' and the core's rolling contact points weighted by the observer |
| senses/grip | the floor friction the robot feels at each sole: what a sliding sole uses |
| senses/touch | what the robot's skin and soles feel, with no branch: upper-body admittance yield, sole trip clearance and continuous twist gating |
| senses/borne | what bears the body off the soles, as felt by the skin: the law's support, the step's contacts |
| senses/field | the blind seek of the robot's pelvis: where the rows wait on a seat not bearing the robot, the robot's height seeks down at the text's speed through a virtual mass and damping |
| senses/observer | the robot's generalized momentum observer, blind, in C (wbc_gmo.c): the drives' torques, encoders and IMU over the chain's M(q), at the kernel's 35 Hz, split over the kernel's patches by four least squares, each normal pushing; a pass over the working set alone (working_envelope_scoper.lisp): the unknowns that can push, the capsule pairs staged within the text's envelope, the same bits as the whole |
| senses/momentum | the robot's momentum observer laid in C once on the law's body: the points, pushes, stops and capsules |
| senses/situation | where the robot is, read from the sensors each pass: the text's caps (`defsituation`) blended over the law's rhythm as far as the robot is in each (`motion.gripped`), the deepest one's name to telemetry (`state['situation']`) |
| law/motion | the pass of the robot's branchless inner law on the sensors alone: sensed, latent, impedance, wrench (or wbc), directional surety and the drives' observers |
| law/waits | the rows of the robot's table that wait a pass - halting the rhythm while the capture point steps the robot, raising the robot while something bears the body, lowering the robot while nothing does - and those that wake the rhythm; in C bit for bit |
| law/gait | the robot's standard gait and modifiers: the walk's parameters as the lisp's streams fold them, moved by named amounts (pace, stride, swing, sway, roll, turn, rock, crouch, lean, width): a gait take's, a catwalk's roll |
| law/swing | a sole that does not stand: where the robot's modes put the sole, or at rest on the floor while something bears the robot |
| law/schema | the robot's shield: the posture's ask held to each near pair's ECBF, least in the mass metric on the pair's evading joints, within their peaks, the rest spilled; the robot's things as the room's boxes, laid once a refresh |
| law/somatic | the kernel's Step 4 on the robot's loop: each leg's reach, hip to sole over the leg's length, rolling the sole's centre of pressure onto the ball from 0.86 to 0.98 of that length by the furniture's told share; what bears the robot off the soles capped at the told share of the robot's weight, at the slide regime the robot's text names (`ortho.SLIDE`: 0.55 deeper, 0.70 forward), never under the lever's rule |
| law/barrier | the barrier on the robot's capture point: the centre of mass's ask held to each support edge's h' + gamma h >= 0 over what bears the robot, as far as the rows lean on what the robot does not feel |
| law/margin | the insert's discrete phase margin: the return ratio of the robot's loop at the kernel's four probe frequencies by a first-order quadrature lock-in, each in turn; the kernel's rollback of K_d and gamma |
| law/supervisor | the anti-spasm insert's numbers laid as the robot's master bus (anti_spasm_supervisor.lisp) |
| moves/seated | the robot's legs and centre of mass sat or sitting down: the knee and ankle a seen seat asks, where they put the centre of mass |
| stack/rounds | the layout of the step's unknowns and the rounds' clips, as wbc_rounds.c: a sole's cone, a contact's push within GROW_N of what the contact bears and the cap, the friction kinetic against a slip felt past SLIDE_M_S along the slide the robot's text says, the faces a wrench is past, what the floor cannot give taken by the robot's inertia striding |
| stack/shrunk | the answer of the robot's step inside the drives' bounds (wbc_shrunk.c): each drive's box, the robot's clamp as derated within the back-EMF bounds, an ask shrunk as one into the clamp |
| texts/dsp | the ortho-DSP suite (lisp/humanoid/suite/), the dual-domain kernel's (lisp/humanoid/kernel/, the ops' mechanisms `kernel`) and the runway's dialect evaluated to gaits: their stages, transitions and maneuvers' acts in order |
| texts/packages | the ortho-DSP's lisp modules on disk: a folder's files, each after those the file's package uses |
| texts/patch | a transition on the robot's loop: lisp read as forms, a morph as contiguous curve rows on the bar grid, begun locked to double support |
| texts/maneuver | the suite's maneuvers as the robot's texts: a stunt's patch played on the one the stunt rises from, the stunt's acts the robot's phases, each paced to the springs, the arms held; a preload pans what bears the robot and the legs' springs to the soles before a cross-fade onto them; the bed's patches read, not played |
| texts/acts | the suite's acts as phases of the robot's text (`maneuver`): an envelope's knee the robot's height, a seat's landing (`seated`), a cross-fade the furniture taking the robot, a cascade or a gate a node a phase, a recline the trunk's ramp, a pendulum refused past the modes' reach |
| texts/curves | the suite's curves as shares of the way, and as quintics for a row's blend |
| texts/voicing | a gait voiced on the row of the robot's walk by the gait's changes off the nominal; what has no voice named, what the robot cannot do refused by name |
| texts/tune | the autotuner's text (meta_ast_autotuner.lisp) on the robot's texts, the suite's and the gym's given as an argument: the grammar, each literal a root reaches where written (the gym's by the slot the literal's clause lays), what each moves of the robot by evaluation, the damped least-squares step, the texts spliced |
| texts/kernel | the dual-domain kernel's ops by the mechanism each feeds; the texts read and their stages' defaults |
| texts/lowering | the kernel's AST-to-SoA lowering: a gait folded into a bank of the kernel's ABI over the robot's nominal's (wbc_soa.h: the text's fields at the ABI's offsets, a biquad a node seeded on the robot's value, the manifolds' weights, the capsules), carried as an rcu table's words; the biquad of the robot's loop in C |
| texts/takes | the mocap takes as rows for the robot's loop: a posture take's voices at the beats, a gait take's amounts on the robot's standard gait, entered over the half period of the robot's leg, told by the bench |
| texts/gcode | humanoid G-code: a general rig's joint angles from a mocap, made the robot's own, read as the robot's program |
| texts/says | what the robot can be told, scanned from the sources themselves - no register written by hand |
| texts/calls | what the robot's law calls, by name, a count each, between two takes: the law's own functions and the C cores |
| texts/kept | a pure function's results kept pickled by key: each call a separate copy, made once |
| process/sprung | the latent loop run: the robot's world read and told through the edge, the law's pass between; the process, paced to the clock: the one thing that moves the robot |
| process/worker | the robot's outer loop and session: discrete commands mapped to continuous setpoints, each logged with the epoch and pass, falls recovered; the page's states |
| process/gaits | the robot's gaits as said: a gait entry heard, laid as rows on the table from where the robot is |
| process/joints | the robot's joints driven as said: a program of poses on the drives' own servos, the law's torques aside |
| process/sensed | the law's sense of the robot at the lay (`wbc.sense`), by the sensors and the estimate |
| process/page | the robot's state as heard by the page: the stage, modes, horizon and things; the tilt from the world |
| process/rcu | the robot's loop and a tuner apart with no lock: rings of the passes, a double bank of tables in 64-byte lines (SoA), a seqlock and a took word between them; the loop's side C (wbc_rcu.h), the block locked in memory |
| process/tap | the side of a tuner in the robot's loop: the raw passes copied (the contacts in C, `wbc_pass_tapped`), cooked and measured on the tuner's core, a table laid at the barrier (lateral crossing, both soles locked, the last blend done) blended minimum-jerk |
| process/worn | the windows of the robot's wear beside the loop: each read and filtered, the load laid LAND passes on |
| process/watch | the robot's telemetry reduced: analyzers firing sparse events on the body's own triggers |
| process/introspect | the latent, impedance and wrench layers of the robot's loop live, for a debugger or the local model to attach to |
| process/kinematics | the robot's measured modes, way-frame kinematics and drive commands named for introspection |
| process/apart | a world stepped in a process apart, paced to the wall and kept to what the page has shown |
| process/aside | a process beside the robot's loop: a module of this tree served alone, asks pickled down stdin |
| process/placed | the robot's processes placed by the host's own topology: a core apart, the loop's on a cache apart |
| process/commit | the commit the robot's recordings are made at: HEAD of the checkout their folder sits in (`head`) |
| identify/sysid | the robot's body identified of the edge alone: Newton-Euler down the tree, the base parameters; the pelvis's rows off the insoles or a load cell |
| identify/regressor | the robot's Newton-Euler regressor: tau = Y(q, v, a) theta, the drives' torques at N states of the model |
| identify/campaign | the stand's campaign; each gearbox and rotor read |
| identify/wear | the robot's drift and a load off the rows on-line; bands, alarms, service |
| identify/identified | the robot's corrections over the build: the least move of the links and drives that fits a campaign, TOML, laid over the law's model whole |
| analyzers/said | what the robot was told and how the robot fared |
| analyzers/phases | the robot's doing's flips, as `told.Run` counts them |
| analyzers/motion | the robot's joints' motion a phase, on the peaks held between snapshots |
| analyzers/support | what bears the robot, as read by `told.Run.borne` and the fall probes |
| analyzers/landing | what of the robot strikes what the robot falls on, how hard and how fast: the world's truth (`struck`) |

- `host/tools/sim/`: look (a HUMANOID recording a stage a row); replay (a
  recording's commands run again, pass for pass); scenarios (each scene
  placed, commanded and judged, a table); stunts (the mocap takes as
  scenarios: a move's measures from joints' places, a take's and the robot's
  alike, the takes' kept in tests/takes/stunts.json); sysid (the robot's
  identification campaign on the stand, tabled, the corrections written);
  strides, normal, looks (a walk's measures, a woman's band, the robot's
  form); identify (a take as an ortho-DSP modifier against the robot's walk,
  numpy alone); suite (the suite's patches and the takes' modifiers played on
  the robot, measured by identify); told (the robot's scenarios, each alone
  on the robot's loop as run by the page); house (the robot's errands from
  every spot of the lodge, said as F says them); ail (the robot driven about
  the lodge on the keys, the faults judged by the world's truth); falls (the
  robot's falls by the world's truth: what struck first, how hard, the
  spasms); pace (the pace of the robot's loop as run by the worker, a craft's
  as flown by the page); introspected (the layers of the robot's law read
  live, each pass's snapshot by name); recording (a recording of the robot's
  loop: blocks, events, each window a table); mocap (the takes' walks
  measured as look measures the robot's); offered (F's errand walked into,
  judged as in test_errands, an ensemble); wearing (the step response of the
  robot's wear filter, an ensemble); inertias (the inertias of the robot's
  figure as MuJoCo compiles them here, bit for bit); pivot (the robot's pivot
  on an open floor: a half turn by a way of turning, measured).

## Suites

| Suite | Holds |
| --- | --- |
| `test_gynoid.py` | the body on fantasy boards (`physics.ENVELOPE` 0, the boards' SOA never binding): clothes, look, a leg by the foot, a virtual and a dynamic machine, the skeleton, the drives' mounts and gearboxes, kinematics as motors |
| `test_dsp.py` | the ortho-DSP suite read as written, the kernel read whole, a patch voiced on the robot's walk by the patch's changes, a gallop, a sprint and a carioca refused by name, the runway's dialect alike, the robot's walk converted against the same walk, unchanged |
| `test_kernel.py` | the dual-domain kernel on the robot's loop: the momentum observer against the skin walking and seated; the chest's yaw leaking nothing standing; what bears the robot weighed as felt; the capture point's barrier; a pulled chair; the observer's working set scoped as whole, bit for bit, walking and crouched |
| `test_tune.py` | the autotuner's text read; the robot's texts given play as files; every literal walked where written, the robot's gym's by slot; each one's reach on the robot - the runway's, the sit's, the walk's -; the autotuner's step a QP; a run's residuals and the verdicts on a step; a link's rings and banks, the robot's walk linked as unlinked bit for bit, the raw passes cooked as MuJoCo reads them, the walk measured at runtime with the loop apart, a table laid at the barrier blending C2 |
| `test_floor.py` | the robot's floor: the plane under the soles, the grip the robot feels, the situations that cap the rhythm |
| `test_situation.py` | the robot's situation: the text's bounds and caps, each entered unannounced told within a second |
| `test_gvs.py` | the measures' dimensionless frame (Hof), SO(3)'s geodesic, the gates on them (`tools/sim/gvs.py`) |
| `test_scenarios.py` | the robot's scenarios that hold (`tools/sim/scenarios.py`): a scene placed, commanded as a player would, the goal met by the world's truth |
| `test_replays.py` | the robot's runs recorded on the page (`tests/replays`), each command at the same pass, none ending in a fall; a fall recorded on the page kept in `tests/replays/falls` till the robot stands (none open) |
| `test_sysid.py` | the robot's identification: drives, links, a payload, boxes, rotors; corrections; a world 15 % off; a harness |
| `test_wear.py` | on-line: a load read walking, a knee's friction and a hip's torque named; a box's play |
| `test_sysid_live.py` | the robot's identification off the stand: the model held to the walk on a world off the figure; the robot's weight and the weight's moments standing on the insoles |
| `test_compiled.py` | the robot's numpy compiled to C (`tools.cores.bodied`) beside numpy's own: the reductions and ties of zeros, the robot's state in place, the sensing at random configurations, the law's compiled parts at every pass walking |
| `test_ported.py` | the hand ports of the robot's law in C beside their python at every pass of the walk, bit for bit: the surety field, the touch's filter, the twist's step, the table's waits, the brace on the solve; each step's time |

## Software Systems Engineering Architecture

The inner modules `test_ortho_texts` holds (`motion`, `touch`, `grip`,
`latent`, `modal`, `impedance`, `swing`, `poise`, `stride`, `treads`,
`rocker`, `vault`, `support`) are branchless: no `if`, no mode string, no
threshold. Commands enter through the outer setpoint loop (`worker`,
`se2.heard_twist`); a situation's depth caps the law's rhythm
(`motion.gripped`) and the situation's name goes out to telemetry
(`state['situation']`).

![Software systems engineering and real-time control architecture](software_layout.svg)
