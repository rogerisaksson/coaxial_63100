# Architecture

## Data-oriented design

One shape on both sides: data in, a step, data out; memory laid once; the
order a table; the hardware at one edge.

| | Target, C11 | Host, Python |
| --- | --- | --- |
| Data | naked structs: a state, an input, an output | `dataclass(slots=True)`, or a numpy structured array: a field a register or channel, a row a board |
| Logic | `void x_step(x_t *s, const x_in_t *in, x_out_t *out)`, the arguments only | `def step(s, u) -> NDArray`, the rows and inputs only, every row at once |
| Memory | static; no heap | laid before the loop: frame, log, buffers |
| Flow | tables of function pointers, walked in order | the cycle: poll, payload into memory, steps in table order, memory out and written |
| I/O | the board layer fills buffers (the sync's latch, DMA, the IMU's record); the cores read them | one edge, `poll` and `push` over `Transport` (framing, CRC, turnaround): a lost frame leaves the row, counted, never raised into a step |

- Target: the cores (`drive thermal ctrl daq filter wbc aero`, and `mppi` and
  `se3` on the host alone) are portable C11, built and tested on this host;
  `drive_step(d, in, stage, out)` is one PWM period; `ctrl.c` steps a part
  through `FILTERS`, `ESTIMATORS`, `REGULATORS`, tables by kind.
- Host: `machine/rig/cyclic.py` - `frame`, `state`, the parts as steps
  (`STEPS`, `machine.rig.parts` step for step), `edge`, `poll`, `push`, `cycle`,
  `run`. `machine.rig.controller.Loop` is the same pass over a dict of
  channels, for the panel and the sequencer.
- Notebooks: the paper's loop in four sections - memory, steps, table, cycle
  (`notebook_examples/cycle.ipynb`).

## Layers

The target: `core/` (CubeMX) -> `board/` (this hardware) -> `comms/` (the
wire) -> the portable C11 cores. The host: `coaxial` -> `machine`, `motor`,
imports one way, `terminal` and `tools` over them - all but `tools.cores`
(the C cores' harnesses), which `machine` and `coaxial` import, and
`tools.emu`, which `coaxial`'s session imports. Every source folder's
purpose and, given a folder, each file's synopsis (Python, C and Lisp):
`python -X utf8 docs/structure.py`. Each module's brief:
`python tools/dev/host_map.py` from host/, each target file's
`python host/tools/dev/target_map.py`. The three as one atlas - the trunk
from the terminal up to the shunts, a node opened at a time, the ties
between files, a word's column, the chain of ties between two nodes:
`python -X utf8 host/tools/dev/atlas.py`, `--html` a page, and the
terminal's SYSTEM ATLAS page. From there: the robot's moves are found as
puppets, sensed phases on the servos played in a scene in memory and a
take's G-code danced there (`tools/sim/puppet.py`, `tools/sim/gcode.py`,
[findings/puppet.md](findings/puppet.md)); the loop's layers are read live
(`machine.process.introspect`, [findings/introspect.md](findings/introspect.md))
and traced a pass at a time (`tools/sim/trace.py`, `tools/sim/told.py`).

## Subjects

| Subject | Holds | Document |
| --- | --- | --- |
| Firmware | the target's layers, the wire's handlers, the portable cores, boot order and the loop, new hardware | [architecture/firmware.md](architecture/firmware.md) |
| Electronics | the board layer a part a file, and what stands in for the layer: board/fake, board/native, board/emu on Renode, world/, the stand-in | [architecture/electronics.md](architecture/electronics.md) |
| Drivetrain | motor to joint: the PMSM, the drive's law, the filter and ctrl/ on the board, the drives as bought, gearboxes, linkages, the buses | [architecture/drivetrain.md](architecture/drivetrain.md) |
| Thermals | a board's heat: the 20-node observer and envelope, the identification, a drive's four nodes and the drive's junction observer in C, the tools | [architecture/thermals.md](architecture/thermals.md) |
| Kinematics | the robot's figure as numbers: segments and masses, a leg's reach, movements' terms, the footprint, MuJoCo's XML, the static model in C, the meta-compiler's tables | [architecture/kinematics.md](architecture/kinematics.md) |
| Solvers | the dense QP, the whole-body stack and the step solved within the bounds by a dual active set, the board's four clipped rounds, the static solver; Python and C row for row | [architecture/solvers.md](architecture/solvers.md) |
| Planners | the latent loop, the one way the robot moves: text to rows, the latent step, the modes, poise, stride, the leap, the twist | [architecture/planners.md](architecture/planners.md) |
| Synth | the robot's loop as a synthesizer feeding the control system: sequencer, notes, oscillator, envelopes, gates, sidechains, modulation - the lingo, a term a thing | [architecture/synth.md](architecture/synth.md) |
| Robotics | the executive any robot runs on, and the robot round the loop: build, world, senses | [architecture/robotics.md](architecture/robotics.md) |
| Process | the robot's run: the worker and the page's process, introspection, checkpoints and hot swaps, engrams, identification, the analyzers | [architecture/process.md](architecture/process.md) |
| Texts | the robot's texts read and played: the DSP suite, the kernel, maneuvers, acts, the lowering | `docs/structure.py host/machine/texts` prints them |
| Eyes and way | the robot's eyes and the map the robot keeps: stereo, gaze, classes, the registry; the way among the things mapped: costs, routes, docks, errands | [architecture/eyes.md](architecture/eyes.md) |
| Aerodynamics | what flies on the shared flight stack: intent as text, kinematics in a vacuum, routines, grounds, the crafts' compiler, the course | [architecture/aerodynamics.md](architecture/aerodynamics.md) |
| Aircraft | the helicopter, the ornithopter and the aerobat: each craft's airframe, sky, law, observer and step, the shared attitude and SO(3) steps | [architecture/aircraft.md](architecture/aircraft.md) |
| Quad | the quad on four boards: the frame, the aero/ core the quad flies on, the action space, the flights, the race | [architecture/quad.md](architecture/quad.md) |
| Host | the library: three domains, the rig and the wire, devices, acquisition, the MCP server, the local model's runner | [architecture/host.md](architecture/host.md) |
| Views | the terminal, the pages and live views, the renderers and the raster kernels in C, the 2D drawings | [architecture/views.md](architecture/views.md) |
| Tests | sizes, cores through ctypes, structure, the relay, tiers, CI | [architecture/tests.md](architecture/tests.md) |
