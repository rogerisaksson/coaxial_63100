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
| `machine/body/footprint` | the robot's footprint by height from `footprint_rows`, scaled to the build: the gap the robot leaves each thing, a turn in place's sweep, end and time |
| `machine/body/footprint_rows` | the footprint as static arrays, written by tools/cores/footprint.py from the robot's own motions on the loop: 32 directions, bands 0.1 m apart, the reach standing, walking, docking, backing and sidestepping, turns in place of 45 to 180 deg either way |
| `wbc/` | the robot's chain on the static model (`wbc_model.c`, written by `tools/cores/model.py`): poses, Jacobians, M, bias, the centre of mass, the angular momentum (`wbc_body.c`), twists and wrenches in body frames |
| `host/tools/cores/` | model: the robot's figure as static arrays (wbc/); reach, terms and footprint: the rows above; manifest: a robot's build and figure as the orthokinematic manifest (`lisp/humanoid/builds/<robot>.manifest.lisp`) |
