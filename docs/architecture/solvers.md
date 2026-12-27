# Architecture: Solvers

The whole-body solvers, in Python and in C row for row: a dense QP and a
stack of QPs, the step the robot's loop runs - one weighted least squares
within the soles' and contacts' bounds -, the board's step without an active
set and the step in closed chains; and the static solver, a machine's
configuration solved of the machine's construction by functions of numbers.
The chain solved over: [kinematics](kinematics.md); what asks for a step:
[planners](planners.md). Findings: [wbc](../findings/wbc.md),
[wrench](../findings/wrench.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/solver`,
`host/machine/stack`). A row here says what the module does not.

| Where | Is |
| --- | --- |
| `wbc/` | on the board: the loop over the chain (wbc_stack.c the levels within the bounds, wbc_solve.c a level's dual active set in the null space of those above) and the step without an active set (wbc_wrench.c, `clipped`'s rounds; a sole's cone, wbc_cone.c; the answer within the clamps, wbc_shrunk.c), device 13 (`coaxial/devices/wbc`); on the host alone: `wrench.step` (wbc_step.c; the legs' maps wbc_maps.c, a patch's rows wbc_patch.c, the bounded solve wbc_rounds.c), `qp.solve` (wbc_qp.c, wbc_qp_interior.c), the closed chains' step (wbc_chain.c; the QP wbc_chain_qp.c and wbc_chain_rows.c, the rows above posture wbc_chain_tasks.c) |
| `se3/` | a pose fitted to weighted points, a Gauss-Newton step about the points' centroid: the turn a 3 by 3 and the shift a division, no place in the world in the curvature; the arena eleven planes of a stride (points, goals about an anchor, weights, then each point's miss and weight kept for the second pass), two passes of sixteen lanes, no branch, the same bits on every target; the turn h (h h + floor^2)^-1 (-b) in double, so a line of points or one point is not turned; Rodrigues' turn by the series, laid back on SO(3) by a step of Newton's and Schulz's; soft weights w / (1 + soft r^2) (se3_sums.c, se3_step.c). Under friction (`se3_grip`) a goal is the point's anchor in the ground, a weight the point's load, a miss a bristle's strain: a spring of the whole stiffness inside the reach mu load / stiffness, on the cone past the reach, mu between rest and sliding by the point's speed off the body's rate, a drag on that speed; `se3_anchored` takes the anchors to where the pose leaves them, g = q - share (q - g), or the step's own first pass does (`take`): the contact's memory. A point's coefficient and kept share alone (se3_law.c: `se3_rubs`, `se3_kept`) are the world's contacts' friction (wbc_world.c). Host only; `host/tools/cores/se3.py` the ctypes harness and numpy twin |
| `host/tools/cores/step.py` | the host's steps in C through ctypes (wbc_step.c, wbc_chain.c), the python twins' bits: the solve the robot's loop runs by default (`sprung`'s `wrench`) |
| `host/tools/cores/qp.py` | `qp.solve` in C (wbc_qp.c) and the dual's QR through ctypes, bit for bit on an exact host |

## Suites

| Suite | Holds |
| --- | --- |
| `test_wrench.py` | the robot's step in the stack's place: a step standing beside the stack's; a contact bearing and sliding, a patch split as felt, a lean handed to the soles, a told slide on the robot's row; the reach rolling the robot onto the ball; the stand, a nudge held, a hop; a singular fall bounded, the surety's authority; the master bus and the buffers |
| `test_wbc_core.py` | the board's step (wbc_wrench.c) beside `clipped.step` standing, swinging and striding; the board's loop beside `machine.stack.wbc.step` standing; wbc_step.c (with asked hands too) and the law in C beside python; the chain's numbers: [kinematics](kinematics.md) |
