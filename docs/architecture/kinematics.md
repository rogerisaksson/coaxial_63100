# Architecture: Kinematics

The robot's figure as numbers, laid once: the build's TOML compiled to
segments, joints, masses, servos and gait; a leg's six joints from the foot
and back; what a leg reaches; the footprint by height; movements by name;
the figure as MuJoCo's XML and as the C core's static model. What moves the
robot: [planners](planners.md); what solves the torques:
[solvers](solvers.md). Findings: [kinematics](../findings/kinematics.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/body`). A row here
says what the module does not.

| Where | Is |
| --- | --- |
| `machine/body/compile` | the static meta-compiler: the build's TOML (`humanoids/<robot>.toml`, `library/`) solved for subtree masses, levers and inertias, servos (each joint's loop, `looped`) and gait tables, cached by content hash under `.cache/compiled/` |
| `machine/body/compile_laws` | the meta-compiler's law tables - the step's loop, surety, touch, brace, waits, drives, se2, stride, impedance, leap, gaits -, read through `machine.body.gait`: stock values at scale 1, Froude-similar at another |
| `machine/body/figure` | the robot's segments, joints and masses, the legs' and soles' dimensions, the skin's capsules and pads; a pose's frames and centre of mass, the stand and the squat; a leg's six joints from the foot and back |
| `machine/body/reach_rows` | the stock build's reach as static arrays, written by tools/cores/reach.py: each limb's mirror, the leg's lengths, the hip yaw's stops, the ankle roll's stroke, the hip's room along the toes by height, the sole's corners |
| `machine/body/term_rows` | the stock build's terms as static arrays, written by tools/cores/terms.py: the terms, those told toward a side, those no driven joint makes, each limb's joints by kind |
| `machine/body/footprint` | the robot's footprint by height from `footprint_rows`, scaled to the build: the gap the robot leaves each thing, a turn in place's sweep, end and time |
| `machine/body/footprint_rows` | the footprint as static arrays, written by tools/cores/footprint.py from the robot's own motions on the loop: 32 directions, bands 0.1 m apart, the reach standing, walking, docking, backing and sidestepping, turns in place of 45 to 180 deg either way |
| `wbc/` | the robot's chain on the static model (`wbc_model.c`, written by `tools/cores/model.py`): poses, Jacobians, M, bias, the centre of mass, the angular momentum (`wbc_body.c`), twists and wrenches in body frames |
| `host/tools/cores/` | model: the robot's figure as static arrays (wbc/); reach, terms and footprint: the rows above; manifest: a robot's build and figure as the orthokinematic manifest (`lisp/humanoid/builds/<robot>.manifest.lisp`) |

## Suites

| Suite | Holds |
| --- | --- |
| `test_metacompiler.py` | the static meta-compiler held to one source a number: gravity stated once, a build compiled anew the cache's bits, an override moving the one number, a scaled figure similar, every number finite, a joint's loop solved of what the joint turns, every humanoid build compiling |
| `test_reach.py` | the reach of the robot's leg: the rows the robot's figure's, what the rows hold within the robot's stops, a place landed in MuJoCo by either limb, the right the left mirrored, two feet's gap, the scaled builds |
| `test_terms.py` | the terms of the robot's movements: the rows the robot's figure's, a term moving the robot in MuJoCo as the name says by either limb, the stops, what the robot has not, the leg's IK bending the joints the terms' way |
| `test_wbc_core.py` | the robot's chain in C against MuJoCo: the arrays the figure's, frames, M, bias, the centre of mass, Jacobians at random configurations; a step's time |
