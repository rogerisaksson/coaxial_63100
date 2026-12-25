# Architecture: Robotics

The executive any robot here runs on, and the robot round the loop
([planners](planners.md)): the build, the world, the senses, the law. The
texts the law reads: [texts](texts.md); the robot's processes, identification
and analyzers: [process](process.md); the figure, the static meta-compiler
and the body's compiled tables: [kinematics](kinematics.md); the whole-body
step: [solvers](solvers.md); the drives: [drivetrain](drivetrain.md); the
eyes and the way among things: [eyes](eyes.md). Findings by subject:
[FINDINGS](../FINDINGS.md#subjects).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine`, `host/machine/body`,
`host/machine/law`, `host/machine/moves`, `host/machine/rig`,
`host/machine/senses`, `host/machine/world`). A row here says what the module
does not.

## The executive

`machine/rig/` (and `machine/errors`): any board family, no import of one;
the `machine/libm` modules: the robot's elementary functions, one set of bits
on every machine.

| Module | Is |
| --- | --- |
| errors | what the machine layer raises: MachineError, a refusal in words a board family's errors subclass, and BusFault, a bus refusing frames systematically; `require`, `checked` |
| rig/parts | the parts a `Loop` is wired from, floats in and out, each made with no arguments: filters (Gain, Slew, Wrap, Rate, LowPass), estimators (SpeedKalman, Eso), regulators (PI, AngleHold, Direct, SpeedPI) |
| rig/ansi | colour in one place: the xterm-256 palette and codes, the grey, board and thermal ramps, cells run as escapes (`run`); escaped text parsed and drawn as an image or a PNG (`parse`, `image`, `png`) |
| rig/hud_locale | the HUD's lettering by the machine's locale (`COAXIAL_LOCALE`, `LC_ALL`, `LANG`, the system's): an Asian locale's own script, half-width katakana elsewhere (`pack`); the cells a grapheme cluster or a wide character takes (`display_width`, `pad_cells`), no column sheared |
| rig/sequencer | lines or tables: a step waits for targets or tests, the step's time a timeout; jumps, routines; check, summary |
| rig/gated | a gate's file read back (`read`), a gate told short by a field's largest entry (`told`); the scope's writer process, each gate piped in and written with the commit HEAD stood at |

## The robot

| Module | Is |
| --- | --- |
| body/cables | the robot's harness off the robot's geometry: five daisy-chained DC trunks, the boards' tap stubs and phase leads (`dc_bus`, the DC link's), five 120-ohm STP RS-485 links (`rs485_buses`, the SIL buses' lines) |
| world/queries | `World`'s asks: a shove, a harness hung and the harness's load cell read, a lace snagged, a board glitched (SOA or hot), a board's gates armed, shorted or off; what the drives draw, gaps between segments and to the floor's slab, the loose hinges, the pose with the soles' loads, work and heat |
| world/wiring | `World`'s boards wired and released: the limbs' bus processes over one shared block (`wire_buses`, `machine.rig.buses`), the `native://` boards (`wire_native`), both closed (`close`) |
| world/floor | the slab, a sill, a patch, a rug, a stair, bricks, a board; a scene's lay (`lay`), the robot's grounds the lodge's deck and stairs among them |
| senses/edge | the one reader of the world for the robot's law - IMU, encoders, sole loads, a skin a segment, insoles - and the one writer of the drives |
| senses/touch | what the robot's skin and soles feel, with no branch: a touch above the soles across the going brakes and stands the robot till RESUME_S after the touch is gone, one along the going walked out, the going toward the push cut for FELT_S; each sole's clearance over an edge EDGE_M up; in C, wbc_touch.c |
| senses/observer | the robot's generalized momentum observer, blind, in C (wbc_gmo.c): the drives' torques, encoders and IMU over the chain's M(q), low-passed at the kernel's 35 Hz, split by least squares over pushes alone (Lawson-Hanson) - the patches' points, a joint on a stop, two capsules touching -, each hinge's row within the hinge's friction band read as friction, solved again till none crosses, 8 rounds at most (WBC_GMO_ROUNDS); a pass over the working set alone (working_envelope_scoper.lisp): the unknowns that can push, the capsule pairs staged within the text's envelope, the same bits as the whole |
| law/motion | the pass of the robot's branchless inner law on the sensors alone: sensed, latent, impedance, wrench (or wbc), directional surety and the drives' observers |
| law/waits | the rows of the robot's table that wait a pass - halting the rhythm while the capture point steps the robot, raising the robot while something bears the body, lowering the robot while nothing does - and those that wake the rhythm; in C bit for bit |
| law/swing | a sole that does not stand: where the robot's modes put the sole, or at rest on the floor while something bears the robot |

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
