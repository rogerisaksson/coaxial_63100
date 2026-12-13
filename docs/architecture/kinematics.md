# Architecture: Kinematics

The robot's figure as numbers, laid once: the build's TOML compiled to
segments, joints, masses, servos and gait; a leg's six joints from the foot
and back; what a leg reaches; the footprint by height; movements by name;
the figure as MuJoCo's XML and as the C core's static model. What moves the
robot: [planners](planners.md); what solves the torques:
[solvers](solvers.md). Findings: [kinematics](../findings/kinematics.md).

| Where | Is |
| --- | --- |
| `machine/body/compile` | the static meta-compiler: the build's TOML (`humanoids/<robot>.toml`, `library/`) solved for subtree masses, levers and inertias, servos (each joint's loop, `looped`) and gait tables, cached by content hash under `.cache/compiled/` |
| `machine/body/compile_laws` | the meta-compiler's law tables - the step's loop, surety, touch, brace, waits, drives, se2, stride, impedance, leap, gaits -, read through `machine.body.gait`: stock values at scale 1, Froude-similar at another |
| `machine/body/compile_ratios` | the dimensionless ratios and Froude numbers `compile` derives the servo and gait tables by |
| `machine/body/peripherals` | the static meta-compiler of the fieldbus's timing, the boards' thermal SOA, cooling, the pelvic harness, the eyes, the world's contact solver and the identification, cached under `.cache/compiled/` |
| `machine/body/peripherals_cfg` | the named design ratios `peripherals` derives by: bus, thermal, eyes, world, service |
| `machine/body/figure` | the robot's segments, joints and masses, the legs' and soles' dimensions, the skin's capsules and pads; a pose's frames and centre of mass, the stand and the squat; a leg's six joints from the foot and back |
| `machine/body/bends` | how each driven joint goes a radian of the robot's modes: the knees' bend, the arms' swing, reach and fold |
| `machine/body/reach` | a leg's reach over the foot, a limb an index and no side in the code: the hip in the foot's frame, margins to the leg's length and stops, the flat place landed, two feet's gap; the stock build's rows (`reach_rows`), another build's compiled from the figure |
| `machine/body/reach_rows` | the stock build's reach as static arrays, written by tools/cores/reach.py: each limb's mirror, the leg's lengths, the hip yaw's stops, the ankle roll's stroke, the hip's room along the toes by height, the sole's corners |
| `machine/body/terms` | the robot's movements by orthopaedic names: a part and a movement, the joint kind, sign and stops; the stock build's rows (`term_rows`), another build's compiled from the figure |
| `machine/body/term_rows` | the stock build's terms as static arrays, written by tools/cores/terms.py: the terms, those told toward a side, those no driven joint makes, each limb's joints by kind |
| `machine/body/mjcf` | the figure as MuJoCo's XML: segments, a motor a joint, contacts, clothes, what hangs loose |
| `machine/body/skeleton` | the skeleton MuJoCo collides, a welded massless body a part riding the part's segment |
| `machine/body/footprint` | the robot's footprint by height from `footprint_rows`, scaled to the build: the gap the robot leaves each thing, a turn in place's sweep, end and time |
| `machine/body/footprint_rows` | the footprint as static arrays, written by tools/cores/footprint.py from the robot's own motions on the loop: 32 directions, bands 0.1 m apart, the reach standing, walking, docking, backing and sidestepping, turns in place of 45 to 180 deg either way |
| `machine/body/defrobot` | the robot's manifest's numbers: the (defrobot NAME ..) the robot's gym's text includes, `tools/cores/manifest.py`'s |
| `wbc/` | the robot's chain on the static model (`wbc_model.c`, written by `tools/cores/model.py`): poses, Jacobians, M, bias, the centre of mass, the angular momentum (`wbc_body.c`), twists and wrenches in body frames |
| `host/tools/cores/` | model: the robot's figure as static arrays (wbc/); reach, terms and footprint: the rows above; manifest: a robot's build and figure as the orthokinematic manifest (`lisp/humanoid/builds/<robot>.manifest.lisp`) |

## Suites

| Suite | Holds |
| --- | --- |
| `test_metacompiler.py` | the static meta-compiler held to one source a number: gravity stated once, a build compiled anew the cache's bits, an override moving the one number, a scaled figure similar, every number finite, a joint's loop solved of what the joint turns, every humanoid build compiling |
| `test_reach.py` | the reach of the robot's leg: the rows the robot's figure's, what the rows hold within the robot's stops, a place landed in MuJoCo by either limb, the right the left mirrored, two feet's gap, the scaled builds |
| `test_terms.py` | the terms of the robot's movements: the rows the robot's figure's, a term moving the robot in MuJoCo as the name says by either limb, the stops, what the robot has not, the leg's IK bending the joints the terms' way |
| `test_wbc_core.py` | the robot's chain in C against MuJoCo: the arrays the figure's, frames, M, bias, the centre of mass, Jacobians at random configurations; a step's time |
