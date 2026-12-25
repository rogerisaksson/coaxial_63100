# Architecture: Texts

The texts the robot's law reads, out of [robotics](robotics.md).

| Module | Is |
| --- | --- |
| texts/dsp | the ortho-DSP suite (lisp/humanoid/suite/), the dual-domain kernel's (lisp/humanoid/kernel/, the ops' mechanisms `kernel`) and the runway's dialect evaluated to gaits: the gaits' stages, transitions and the maneuvers' acts in order |
| texts/packages | the ortho-DSP's lisp modules on disk: a folder's files, each after the files the file's package uses |
| texts/patch | a transition on the robot's loop: lisp read as forms, a morph as contiguous curve rows on the bar grid, begun locked to double support |
| texts/maneuver | the suite's maneuvers as the robot's texts: a stunt's patch (`PLAYED`: the chair's sit and rise, the bed's lie, leg and rise, the floor's rise) played on the gait the stunt rises from, the seen furniture's height the patch's key; the acts the robot's phases, each paced to the springs, the arms held, what bears the robot carried till the soles are given back; an act's `:joint-program` played from the phase's first tick (`programs`) |
| texts/acts | the suite's acts as phases of the robot's text (`maneuver`): an envelope's knee the robot's height, a seat's landing (`seated`), a cross-fade the furniture taking the robot, a cascade or a gate a node a phase, a recline the trunk's ramp, a pendulum the pelvis listed and turned onto the hip (a slew past the modes' reach refused), a latch the encoders' reading, a seek the fists set on a seat over the shins |
| texts/acts_hands | the seek of `acts`: the robot's fists lifted over a seat higher than the robot's shins, down onto it and held where they bear (`sought`), refused by name where the arms or the legs cannot |
| texts/curves | the suite's curves as shares of the way, and as quintics for a row's blend |
| texts/voicing | a gait voiced on the row of the robot's walk by the gait's changes off the nominal; what has no voice named, what the robot cannot do refused by name |
| texts/tune | the autotuner's text (meta_ast_autotuner.lisp) on the robot's texts, the suite's and the gym's given as an argument: the grammar, each literal a root reaches where written (the gym's by the slot the literal's clause lays), what each moves of the robot by evaluation, the damped least-squares step, the texts spliced |
| texts/defmove | a move's text (`defmove`) laid as its tables, and proved: one that could leave the robot nowhere is refused, by what (`checked`) |
| texts/kernel | the dual-domain kernel's ops by the mechanism each feeds; the texts read and each stage's defaults |
| texts/lowering | the kernel's AST-to-SoA lowering: a gait folded into a bank of the kernel's ABI over the robot's nominal's (wbc_soa.h: the text's fields at the ABI's offsets, a biquad a node seeded on the robot's value, the manifolds' weights, the capsules), carried as an rcu table's words; the loop's pass of a node's biquad, float32 as wbc_soa.c runs the biquad |
| texts/takes | the mocap takes as rows for the robot's loop: a posture take's voices at the beats, a gait take's amounts on the robot's standard gait, entered over the half period of the robot's leg, told by the bench |
| texts/gcode | humanoid G-code: a general rig's joint angles from a mocap, made the robot's own, read as the robot's program |
| texts/says | what the robot can be told, scanned from the sources themselves - no register written by hand |
| texts/calls | what the robot's law calls, by name, a count each, between two takes: the law's own functions and the C cores |
| texts/kept | a pure function's results kept pickled by key, in memory and under `.cache/compiled/texts`: each call a separate copy, made once |

## Suites

| Suite | Holds |
| --- | --- |
| `test_dsp.py` | the ortho-DSP suite and the maneuvers read as written, every patch ending in the anti-spasm insert, a patch voiced on the robot's walk by the patch's changes, a gallop, a sprint and a carioca refused by name, the runway's dialect alike, the robot's walk converted against the same walk, unchanged, the side-lie read and refused by name |
| `test_tune.py` | the autotuner's text read; the robot's texts given play as files; every literal walked where written, the robot's gym's by slot; each one's reach on the robot - the runway's, the chair sit's -; the step damped least squares within the text's trust region; a run's residuals and the verdicts on a step; a link's rings and banks, the robot's walk linked as unlinked bit for bit, the raw passes cooked as MuJoCo reads the passes, the walk measured at runtime with the loop apart, a table laid at the barrier blending C2 |
