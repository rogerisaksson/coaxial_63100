# Architecture: Robotics

The executive any robot here runs on, and the robot round the loop
([planners](planners.md)): the build, the world, the senses, the law. The
texts the law reads: [texts](texts.md); the robot's processes, identification
and analyzers: [process](process.md); the figure, the static meta-compiler
and the body's compiled tables: [kinematics](kinematics.md); the whole-body
step: [solvers](solvers.md); the drives: [drivetrain](drivetrain.md); the
eyes and the way among things: [eyes](eyes.md). Findings by subject:
[FINDINGS](../FINDINGS.md#subjects).

## The executive

`machine/rig/` (and `machine/errors`): any board family, no import of one;
the `machine/libm` modules: the robot's elementary functions, one set of bits
on every machine.

| Module | Is |
| --- | --- |
| rig/roles | Input, Stream, Output, Controller; Part: Filter, Estimator, Regulator |
| errors | what the machine layer raises: MachineError, a refusal in words a board family's errors subclass, and BusFault, a bus refusing frames systematically; `require`, `checked` |
| libm | the robot's elementary functions under numpy's names, sin to power, and a whole power as products (`sq`, `cube`, `quart`), never `**`: wbc_libm.h's bits on every machine through `tools.cores.libm_quick`, else the numpy twin |
| libm_twin | wbc_libm.h's twin in numpy, IEEE 754's basic operations and square root alone: the bits `test_libm.py` holds the C to, and `machine.libm`'s fallback where no compiler builds the extension |
| libm_tables | the libm's polynomial coefficients and tables, written by `tools/cores/libm.py` |
| libm_bound | MuJoCo loaded once a process with MuJoCo's libm imports bound to the robot's functions: mujoco.dll's import table on Windows, libmujoco.so's GOT on Linux, floor and sqrt left |
| rig/controller | a Loop of Feedbacks over float channels |
| rig/cyclic | the controller's pass data-oriented: a frame, the parts as steps over rows, one edge |
| rig/parts | the parts a `Loop` is wired from, floats in and out, each made with no arguments: filters (Gain, Slew, Wrap, Rate, LowPass), estimators (SpeedKalman, Eso), regulators (PI, AngleHold, Direct, SpeedPI) |
| rig/panel | a loop's panel in a notebook, in the terminal's motif: the feedbacks listed with + and -, the selected one's picture, channels, slots and parameters, save; a change applied to the running loop at once |
| rig/wiring | a wired `Loop` as the terminal draws the loop: a box per setpoint group, source, part and sink in flow order, a channel one ink wherever the channel appears; one feedback as a block diagram (`feedback`) |
| rig/ansi | colour in one place: the xterm-256 palette and codes, the grey, board and thermal ramps, cells run as escapes (`run`); escaped text parsed and drawn as an image or a PNG (`parse`, `image`, `png`) |
| rig/hud_locale | the HUD's lettering by the machine's locale (`COAXIAL_LOCALE`, `LC_ALL`, `LANG`, the system's): an Asian locale's own script, half-width katakana elsewhere (`pack`); the cells a grapheme cluster or a wide character takes (`display_width`, `pad_cells`), no column sheared |
| rig/sequencer | lines or tables: a step waits for targets or tests, the step's time a timeout; jumps, routines; check, summary |
| rig/alarms | L H logged; LL HH and stop() trip; the sequencer's hooks |
| rig/nodes | the application's IO: a board a `Node` (a type, a bus and unit, modules of float channels, the actuators the board offers), the boards on every bus found by each family of FAMILIES (`Nodes.discover`), loops over the nodes' channels |
| rig/machine | Machine, Actuator, fit; node_hz: a feedback the node runs, the host forwarding |
| rig/modes | where a machine's boards run: the hardware, a stand-in, the boards' images emulated, or none (`ExecutionMode`); the tiers the robot's page affords in real time by the machine's cores (`TIERS`, `chosen`), one line of the tier chosen and what each other tier would take (`told`, at the page's boot) |
| rig/routines | machine types (`TYPES`): a body of subsystems, a bus each, and the routines a program calls by name |
| rig/live | a machine run live: a chunk checked whole and played from a buffer of `horizon` seconds, text fed a line at a time, `wait` answering in one line; a failsafe after `timeout` seconds of silence |
| rig/simulated | the robot's other boards stood in: a battery pack and a head camera |
| rig/virtual | VIRTUAL: a type's joints where told, no board |
| rig/dynamic | a body with mass as a Machine's nodes: a drive a joint, the pelvis's pose (`machine.world.physics`) |
| rig/streams | the streams of the robot's subsystems, each on a separate clock: what a gate records of the robot |
| rig/gate | the robot's streams gated to a file as a scope acquires: a trigger, the windows around the trigger, re-armed |
| rig/gated | a gate's file read back (`read`), a gate told short by a field's largest entry (`told`); the scope's writer process, each gate piped in and written with the commit HEAD stood at |

## The robot

| Module | Is |
| --- | --- |
| body/build | the build as made: the chassis' tubes, the guards and the shells, what they hold, the drives where they sit |
| body/guards | the guards as built: foam slabs on the limbs and the trunk on steel struts off the tubes, or clipped on carbon hoops where the build tells hoops (`HOOPS`) - the masses and the boxes the floor and the robot's own segments meet |
| body/gait | the gait numbers of the robot's build: each derived on the build, Froude-similar on another's leg and mass |
| body/capsules | the kernel's 18 capsules by name and pair on the robot's skin, the clearances in closed form and their log-sum-exp, each pair's and each capsule's evading joints (the text's barriers' and synergies') |
| body/bemf | the torque bounds of the robot's drives under back-EMF: the kernel's quadrant law on the DC link's volts, the bounds of the boards' current loops |
| body/dclink | the robot's DC link: the packs and the boards' capacitance under the drives' power, the boards' d-axis bleed past the text's onset |
| body/battery | the robot's pack as the cells are: the rest volts by the charge left along the maker's curve (`library/cells.toml`), the resistance by temperature and charge, the bus sagging under the drives' draw and lifted braked into (`drawn`); `CHARGED` the share of the charge the BMS stops at |
| body/cables | the robot's harness off the robot's geometry: five daisy-chained DC trunks, the boards' tap stubs and phase leads (`dc_bus`, the DC link's), five 120-ohm STP RS-485 links (`rs485_buses`, the SIL buses' lines) |
| body/carried | what each drive turns a posture at a time, read off the segments as built: the limb swinging, the body a planted sole carries about the joint, and gravity's tipping stiffness on the carried body (`table`) |
| body/looped | the servo table solved: a drive's stiffness the stiffer of the limb's and the stance's needs under the structure's series stiffness and the phase margin the bus's dead time leaves, the damping by one ratio (`machine.solver.loops`, `control.toml`'s targets); read by the programs on the boards' servos (`machine.process.joints`) and the stand's campaign, never by the law |
| body/fits | a bought unit's fit as the library states the fit: the still body's and the hub's drums (`drums`), the front wall the unit hangs in on elastomer bushes and the turn the unit winds there at the momentary torque (`hung`), the joint's fitted mass (`mass`) |
| body/thermals | a drive's thermal figures off the parts library and the build: the stator's heat capacity, the board's mount to the stator, clothing's insulation by kind (ISO 9920); the rows `machine.body.heat` keeps a joint's drive by |
| body/rc_servo | model servos as bought (`library/servos.toml`), the crafts': a servo's speed and stall torque at a bus's volts on the line between the datasheet's two (`at`), a bank stepped as world_servo.c's columns, bit for bit (`Bank`) |
| world/physics | DYNAMIC: the figure in MuJoCo at a 1 ms step, a drive a joint holding the drive's setpoint by PD, on the limbs' buses or in the world |
| world/queries | `World`'s asks: a shove, a harness hung and the harness's load cell read, a lace snagged, a board glitched (SOA or hot), a board's gates armed, shorted or off; what the drives draw, gaps between segments and to the floor's slab, the loose hinges, the pose with the soles' loads, work and heat |
| world/wiring | `World`'s boards wired and released: the limbs' bus processes over one shared block (`wire_buses`, `machine.rig.buses`), the `native://` boards (`wire_native`), both closed (`close`) |
| world/room | the robot's glazed mountain lodge: timber walls, a glass gable holding the door, a roof under snow, a deck with a glass rail and a stone terrace a step up, a loft stair; the furniture, a lamp |
| world/boxed | the lodge's boxes as the page and the robot's eyes' stand-in see the boxes, a moved one told anew: each prop's kind, centre, half sizes and turn, the door at the door's swing, the lamp lit (`props`); the stool drawn round (`rounds`) |
| world/floor | the slab, a sill, a patch, a rug, a stair, bricks, a board; a scene's lay (`lay`), the robot's grounds the lodge's deck and stairs among them |
| world/shown | what lies on the floor as the robot's page shows the floor: the floor's events, chairs, bed and slopes as boxes (`props`), each contact's dent in the mattress (`dents`) |
| world/chair | a chair's body as parked by the floor: the seat at a height, the back, the four legs |
| world/loose | the room's loose things: free bodies on the floor, held there by their feet's grip alone |
| world/stiction | friction at rest and sliding on MuJoCo's contact rows: a row sprung on the contact's slip since sticking holds the load; past the cone the slip yields and the contact slides on the sliding share (`loose.shares`), sticking again inside the sliding cone; in C between MuJoCo's step's halves and after the step (wbc_world_stuck, wbc_world_slipped), to the bit |
| world/harness | the robot's harness: the pelvis hung as found by springs on place and turn, and the load cell |
| world/hoses | the robot's hoses across the joints in a MuJoCo world of the hoses' own (`World`): MuJoCo's cables hung from the fittings (`spans`, the build's `hoses/<build>.toml`), the segments carried on (`follow`), each hose's centre line (`lines`); a hose's pull on the robot left out |
| world/steps | the world's steps between MuJoCo's in C, where nothing else is asked of them (`tools.cores.world`) |
| world/passing | the world's pass in C laid once (wbc_pass.c): the struct pointed at the robot's arrays and MuJoCo's |
| world/struck | what of the robot touches anything else, the world's truth: what struck, how hard, how fast |
| world/referee | the robot's fall judged, the referee's: what of the robot touches the ground, beside the robot's law and no part of the law |
| senses/edge | the one reader of the world for the robot's law - IMU, encoders, sole loads, a skin a segment, insoles - and the one writer of the drives |
| senses/estimate | the pelvis's place and speed of what the robot measures: the IMU carried, drawn to the bearing insoles; how fast they slide |
| senses/inekf | the robot's pelvis by a right-invariant EKF on SE_2+3(3) beside the estimate: the IMU's pass means, the soles' and the core's rolling contact points weighted by the observer |
| senses/grip | the floor friction the robot feels at each sole: what a sliding sole uses |
| senses/touch | what the robot's skin and soles feel, with no branch: a touch above the soles across the going brakes and stands the robot till RESUME_S after the touch is gone, one along the going walked out, the going toward the push cut for FELT_S; each sole's clearance over an edge EDGE_M up; in C, wbc_touch.c |
| senses/borne | what bears the body off the soles, as felt by the skin: the law's support, the step's contacts |
| senses/field | the blind seek of the robot's pelvis: where the rows wait on a seat not bearing the robot, the robot's height seeks down at the text's speed through a virtual mass and damping |
| senses/observer | the robot's generalized momentum observer, blind, in C (wbc_gmo.c): the drives' torques, encoders and IMU over the chain's M(q), low-passed at the kernel's 35 Hz, split by least squares over pushes alone (Lawson-Hanson) - the patches' points, a joint on a stop, two capsules touching -, each hinge's row within the hinge's friction band read as friction, solved again till none crosses, 8 rounds at most (WBC_GMO_ROUNDS); a pass over the working set alone (working_envelope_scoper.lisp): the unknowns that can push, the capsule pairs staged within the text's envelope, the same bits as the whole |
| senses/momentum | the robot's momentum observer laid in C once on the law's body: the points, pushes, stops and capsules |
| senses/situation | where the robot is, read from the sensors each pass: the text's caps (`defsituation`) blended over the law's rhythm as far as the robot is in each (`situation.gripped`), the deepest one's name to telemetry (`state['situation']`) |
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

The texts the robot's law reads: [texts](texts.md). The robot's processes,
identification and analyzers: [process](process.md).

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
| `test_gynoid.py` | the body on fantasy boards (`physics.ENVELOPE` 0, the boards' SOA never binding): clothes, the mechanism and actuator views, a leg by the foot, a virtual and a dynamic machine, the skeleton, the drives' gearboxes, mounts and units' bearings, every build run, the static compiler, the tiers by the machine's cores, the referee and the drives' averages in C |
| `test_kernel.py` | the dual-domain kernel on the robot's loop: the kernel's texts read whole; the momentum observer against the skin walking and seated; the chest's yaw leaking nothing standing; what bears the robot weighed as felt; the capture point's barrier; a pulled chair; the DC link under the link's clamp; the field's seek of a seat not found; the invariant EKF drifting less than the estimate; the observer's working set scoped as whole, bit for bit, walking and rising from a seat |
| `test_floor.py` | the robot's floor: the plane under the soles and a grown prop bearing, the grip the robot feels, the situations that cap the rhythm; a lie and a scoot on the floor, the legs' release and the release's order, the tour's rises from the chair and the bed, an errand refused by name lying on the floor |
| `test_situation.py` | the robot's situation: the text's bounds and caps, each entered unannounced told within a second |
| `test_gvs.py` | the measures' dimensionless frame (Hof), SO(3)'s geodesic, GVS and the gait profile score, the gates on the measures refusing a hesitant, limping or stiff start (`tools/sim/gvs.py`); the ballistic wire's rows; a take drawn as a strip |
| `test_scenarios.py` | the robot's scenarios that hold (`tools/sim/scenarios.py`), each laid turned three ways (`WOBBLES`): a scene placed, commanded as a player would, the goal met by the world's truth; the referee judging by touch |
| `test_replays.py` | R's recording, a row a state and the commands beside the rows; the robot's runs recorded on the page (`tests/replays`), each command at the same pass, none ending in a fall; a fall recorded on the page kept in `tests/replays/falls` till the robot stands (none open) |
| `test_compiled.py` | the robot's numpy compiled to C (`tools.cores.bodied`) beside numpy's own: the reductions and ties of zeros, the robot's state in place, the sensing at random configurations, the law's compiled parts at every pass walking; the tracer's rules, powers and a singular solve held to numpy's own, a part a shape, a method not held left numpy's; the aircraft's substeps and laws in C |
| `test_ported.py` | the hand ports of the robot's law in C beside the python at every pass of the walk, bit for bit: the surety field, the touch's filter, the twist's step, the table's waits, the brace on the solve, each step's time; the wait while a move plays, the bed exit, the floor scoot and the sensed moves (`bed-entry`, `chair-mount`, `chair-dismount`); the parts' leaves laid in C |

## Software Systems Engineering Architecture

The modules `test_ortho_texts` holds to no branch (`tools/dev/hot_static.py`)
have no `if` statement or expression, `while`, `match`, `try`, boolean
operator, lambda, class or `with`. PURE has no loop or dict either: the law's
`latent`, `impedance`, `swing`, `stride`, `treads`, `vault`, `rocker`, `poise`
and `support`, the moves' `fours`, `crawl` and `bedside`, the world's
`groundwork` and `substrate`; `modal` keeps a dict for the stack's ask alone;
INNER is `motion`, `touch` and `grip`. Commands enter through the outer
setpoint loop (`worker_heard.heard`, `se2.heard_twist`); a situation's depth
caps the law's rhythm (`situation.gripped`) and the situation's name goes out
to telemetry (`state['situation']`).

![Software systems engineering and real-time control architecture](software_layout.svg)
