# Architecture: Aerodynamics

What flies, on one flight stack: intent as text, the kinematics in a vacuum,
figures as rows and routines as cards, the grounds and the courses, the
static compiler of the crafts' spec, the wing and the planner a plane flies
on. The helicopter, the ornithopter and the aerobat, each a law and a
compiled step: [aircraft](aircraft.md); the quad and the C core the quad
flies on: [quad](quad.md). Findings: [aircraft](../findings/aircraft.md),
[envelope](../findings/envelope.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/aircraft`). A row here
says what the module does not.

| Module | Is |
| --- | --- |
| compile_drive | the crafts' drive laid for `compile`: the world's step from the inverter's switching carrier (`solver.drivetrain`), the quad's hover speed and spin-up, `pull`'s table - motor, inverter clamps, a row a half volt, 41 charges |
| aerolisp | flight intent as text - `(stream_inject ..)`: latent targets, a stiffness and a damping a mode, an oscillator, task constraints - compiled to aero/'s payloads, a stream laid over the one before; a craft's text compiled whole (`compile_manifest`): `include`, `defblock`, a `defvehicle` of blocks by `use`, `defstunt`, `defroutine` - the vehicle's blocks by kind, streams, stunts and routines |

- The texts, under `lisp/aircraft/`: `aerodynamics.lisp`, `dynamics.lisp`
  and `kinematics.lisp` shared; `quadcopter.lisp`, `helicopter.lisp`,
  `ornithopter.lisp` and `aerobat.lisp` a craft each, `<craft>_heavy.lisp`
  and `quadcopter_15in.lisp` the variants on `crafts.toml`;
  `flights/<craft>.lisp` a craft's flights and the variants';
  `COAXIAL_<KIND>` names the text a process flies as the kind.
- Drawn by `coaxial/graphics/` (`quadcopter`, `helicopter`, `ornithopter`,
  `aerobat`, on `craft_view`'s shared rendering); flown on
  `terminal/views/<kind>/` and `show_<kind>.py`, the kind `quad`,
  `helicopter`, `ornithopter` or `aerobat` ([views](views.md)).
- `test_metacompiler_crafts.py` holds `crafts.toml` to the compilers: no
  craft states again what the shared section or the craft gives, the
  aerobat's lift slope and drag due to lift of the wing's own aspect ratio
  and span efficiency, the floor's friction for friction alone, a heavy
  frame with the radii of gyration kept, the quad's hover solved once,
  every flying text's three loops solved of the text's own blocks
  (`attitude`).
- `test_mppi_core.py` holds mppi/ to form - no jump the data decides, no
  flag set from the data in the host's code, no warning -, the costs to the
  numpy twin's on the CPU and on a card, the twin's forces to the plant's.
- The helicopter's, the ornithopter's and the aerobat's suites:
  [aircraft](aircraft.md).

## Aircraft Flight Stack & Real-Time SO(3) Control Architecture

![Aircraft flight stack and real-time SO(3) control architecture](aircraft_software_layout.svg)
