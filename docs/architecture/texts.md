# Architecture: Texts

The texts the robot's law reads, out of [robotics](robotics.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/texts`). A row here
says what the module does not.

| Module | Is |
| --- | --- |
| texts/dsp | the ortho-DSP suite (lisp/humanoid/suite/), the dual-domain kernel's (lisp/humanoid/kernel/, the ops' mechanisms `kernel`) and the runway's dialect evaluated to gaits: the gaits' stages, transitions and the maneuvers' acts in order |
| texts/acts_hands | the seek of `acts`: the robot's fists lifted over a seat higher than the robot's shins, down onto it and held where they bear (`sought`), refused by name where the arms or the legs cannot |
| texts/kept | a pure function's results kept pickled by key, in memory and under `.cache/compiled/texts`: each call a separate copy, made once |

## Suites

| Suite | Holds |
| --- | --- |
| `test_dsp.py` | the ortho-DSP suite and the maneuvers read as written, every patch ending in the anti-spasm insert, a patch voiced on the robot's walk by the patch's changes, a gallop, a sprint and a carioca refused by name, the runway's dialect alike, the robot's walk converted against the same walk, unchanged, the side-lie read and refused by name |
| `test_tune.py` | the autotuner's text read; the robot's texts given play as files; every literal walked where written, the robot's gym's by slot; each one's reach on the robot - the runway's, the chair sit's -; the step damped least squares within the text's trust region; a run's residuals and the verdicts on a step; a link's rings and banks, the robot's walk linked as unlinked bit for bit, the raw passes cooked as MuJoCo reads the passes, the walk measured at runtime with the loop apart, a table laid at the barrier blending C2 |
