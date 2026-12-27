# TODO

Open work. An item is a gap and a DOD (done when); the measurements are in the
files under docs/FINDINGS.md. An item whose DOD is met is deleted by the commit
that meets it, and that commit says how: `git log -S "words of it" -- docs`
finds both. The items by subject: the table under [Subjects](#subjects).

## Goal

- A running biped of minimal mechatronic complexity with headroom in the dynamic
  range: the fewest motor types and gearboxes; every joint air-cooled, a third
  of the board's back on an aluminium holder on the joint's motor or gearbox, no
  other cooling.
- Drives sized in the gym's scenes for simplicity, DFM and printing: few
  variants of toleranced parts (gearboxes, electronics); stock lengths,
  linkages and ball bearings.
- End to end: the LLM writes text of balance, rhythm and elasticity, the
  robot's latent loop runs the text, the torques go over the bus to the boards'
  firmware and drives, emulated or on the bench.
- Under the text no rule a case and no branch: flat static arrays, a mode a
  spring, a landing read from the robot's capture point.
- Avoid all conditional logic (`if`-statements, boolean gates, discrete mode
  switches, string-name checks and hard thresholds) in favour of continuous
  physical and mathematical formulas: SE(3) kinematics, Euler-Lagrange
  dynamics, smooth convex blends and support-polygon projections. Whether the
  robot walks, stands, sits on a chair, lies on a bed or leans on an obstacle is
  implicit in the continuous SE(3) and modal state vectors; discrete labels
  project strictly outward (`machine.senses.situation` -> `state['situation']`).
- A special case means the problem needs a more general form.

## Subjects

| Subject | File |
| --- | --- |
| Scenarios, by the general case: each a test in MuJoCo, in order | [todo/scenarios.md](todo/scenarios.md) |
| The somatic dual-domain kernel: seven steps on the robot's loop, five tests in the lodge | [todo/protocol.md](todo/protocol.md) |
| The 32 base moves: each on the robot's loop, as texts, or a gap with a prerequisite | [todo/moves.md](todo/moves.md) |
| The bench: what the board has still to show | [todo/bench.md](todo/bench.md) |
| Flight pages: no open items | [todo/flight.md](todo/flight.md) |
| Host: no open items (physical COM4 bench work in bench.md) | [todo/host.md](todo/host.md) |
| The robot's wayfinder: the dock and the way round things, planned apart | [todo/wayfinder.md](todo/wayfinder.md) |
