# Architecture: Planners

The loop in a synthesizer's terms, a term a thing: [synth](synth.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/law`,
`host/machine/moves`, `host/machine/texts`, `host/machine/world`). A row here
says what the module does not.

The latent loop, the robot's one way to move: a text compiled to rows, the
latent state stepped, the body's modes and their springs rendered into the
whole-body loop's ask ([solvers](solvers.md)), then the drives. Run by the
robot's law ([robotics](robotics.md)). Findings:
[orthokinematics](../findings/orthokinematics.md),
[leap](../findings/leap.md).

| Module | Is |
| --- | --- |
| law/se2 | the robot's twist on the loop, a pass in C bit for bit (`twisted`, wbc_twist.c): the heading slewed to a heading told or turned at the twist's stance turn, aligned to the walk and kept within a slack of the pelvis's yaw, the frame turned with the heading; the walked twist eased from the measured velocity; the rhythm flipped to the sway's way and modulated (`rhythm`); the waist and the head turned to look along the way; the floor's height and pitch under the bearing soles' cells (`floored`); `se2_gaits` re-exported |
| moves/leap_queue | a hop queued on the robot's table (`stride_hop`): walking or running ahead on a flat floor, gathered as the swinging sole lands and leapt in stride; else braked, stood, hopped and the gait resumed; the load phase's rows stretched by the held Space's charge (`update_leap_charge`); both `leap`'s |

- The texts: `gynoid_mesomorph_medium.lisp` (and the builds' `_bought`,
  `_coax`, `_packs`, `_performance`, `_r80`, `_s95`, `_s105`),
  `gait_base.lisp`, `postures_base.lisp`, `motion.lisp`, `situations.lisp`,
  `examples.lisp`.
- `host/tools/sim/`: ortho (the robot's latent loop as run on the page,
  traced; `--walk --look` the walk's look); hop (a hop on the whole-body
  stack, `--core` on the loop in C: thrown, landed, the soles released by
  `leap`).

## Suites

| Suite | Holds |
| --- | --- |
| `test_ortho_texts.py` | a text compiled to rows, what is no text refused, the law's code branchless; the gym's entries' cache following the compiler's files |
| `test_ortho.py` | the state blended and turned; crouched, shifted, bowed, on one sole, hopped; the walk on the robot's own payloads, held to the band and the form (`normal.BAND`, `looks.FORM`); the first texts as given; the gym's worker, keys |
