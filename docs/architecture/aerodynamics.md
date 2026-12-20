# Architecture: Aerodynamics

What flies, on one flight stack: intent as text, the kinematics in a vacuum,
figures as rows and routines as cards, the grounds and the courses, the
static compiler of the crafts' spec, the wing and the planner a plane flies
on. The helicopter, the ornithopter and the aerobat, each a law and a
compiled step: [aircraft](aircraft.md); the quad and the C core the quad
flies on: [quad](quad.md). Findings: [aircraft](../findings/aircraft.md),
[envelope](../findings/envelope.md).

| Module | Is |
| --- | --- |
| compile | the crafts' static meta-compiler: `crafts.toml` and the parts library (motors, inverters, propellers, servos, materials, control, world) solved to every craft's and variant's AeroLisp blocks and the runtime parts - pack, pull, aerokin, wingborne, aerobat, so3, mpc, mujoco, gimbal, instruments, servos, weather -, cached under `.cache/compiled/` |
| compile_drive | the crafts' drive laid for `compile`: the world's step from the inverter's switching carrier (`solver.drivetrain`), the quad's hover speed and spin-up, `pull`'s table - motor, inverter clamps, a row a half volt, 41 charges |
| compile_control | the crafts' control blocks for `compile`: each craft's governor, the arena's heights, climb, orbit and holds, the tic-toc's swing, a pitch and roll impedance solved of each craft's own blocks (`solved`), the observers' bandwidths |
| compile_parts | the crafts' runtime parts for `compile`: the flight pack, the quad's handoff, the plane's law on wheels and wing-borne, the planner's floor and the same floor as MuJoCo's contacts, the gimbal, the instruments, the servos, the weather |
| design | the ratios `compile`, `polars` and `airframes` share, in one place: stock tube diameters, composite areal densities and inertia geometry, arena sizing, drive-load and flapping drag shares, the pull table's grid, the MuJoCo hulls, and each law's tuning tables (quad core, MPC, wing, aerobat, SO(3), instruments) |
| polars | static aerodynamic polars and rotor geometry: thrust and torque coefficients, the rotors laid round a frame, propeller inertia, the aerobat's wing of the drawn form, span efficiency, propwash share and drag due to lift; the rotors', swashplate's, tail rotor's, flapper's and surfaces' blocks and each craft's drive-load shares (`aero_blocks`) |
| airframes | the composite inertia of each frame's tubes, wings, skids and drives; every frame's and heavy variant's rigid-body and inverter-heatsink blocks, the radii of gyration kept; the flight arena's heights, speeds and envelopes of geometry and hover loading (`arena`) |
| aerolisp | flight intent as text - `(stream_inject ..)`: latent targets, a stiffness and a damping a mode, an oscillator, task constraints - compiled to aero/'s payloads, a stream laid over the one before; a craft's text compiled whole (`compile_manifest`): `include`, `defblock`, a `defvehicle` of blocks by `use`, `defstunt`, `defroutine` - the vehicle's blocks by kind, streams, stunts and routines |
| aeroblocks | AeroLisp's physical, dynamic and kinematic block schemas and a section compiled on them; a `defvehicle`'s attitude impedance solved of the vehicle's own blocks (`solved`) where the text pins none |
| aeroscale | a block resized by the text (`derived`): what follows from the fields the text states, scaled from the block the text's inherits - a rotor's thrust by its radius^4, a wing's by its span, its chord and its beat |
| aerokin | the quad's kinematics in a vacuum, no branch: a row of `aerobatics`' setpoints and the flying frame to aero/'s payload - a collective, the tilt of the rotors' axis in the heading, the rates the turn gives |
| aerobatics | a figure a row of setpoints (`aerokin`'s), a routine a card of figures |
| grounds | the gates in the air and what stands about them; `world` the rotorcraft's, the grounds for the course and the airfield for the routines |
| airfield | the aerobat's runway and the lap laid for a plane - an air gate, a limbo, a hoop, a slalom of five pylons, a knife gate on one line of arcs flown by L1 -, the circuit and the final onto the runway, what stands about the runway |
| opening | the aerobat's opening off the runway, laid on the airfield's lines and followed as the lap is: a knife-edge pass and a slow rolling harrier along the runway, the full-runway torque-roll walked in the hover; rows for the aerobat's card |
| course | the gates among trees, houses and cars, a lap a line flown as rows; `flown` any laid line; `craft_setup` the helicopter's and the ornithopter's card on the crafts' own crossings |
| course_line | the course line's kinematics: the 16 gates' tuned crossings for the quad, the helicopter and the ornithopter (`WAYS`, `HELI_WAYS`, `ORNI_WAYS`), a tilt loop's swing and lead, the thrust reserve the law keeps, a decoupled craft's acceleration sphere, the nearest point on the line, the fastest speed through a bend and the pull left along the way |
| sweep | the rotorcraft's sweep past the spectator before the figures, out down the runway and back past the spectator |
| wingborne | a plane's wing and tail in the air, the run on wheels and the law wing-borne |
| se3mpc | a plane's flight on SE(3) by sampled predictive control on the airframe's own forces (`Mppi`): rollouts of the throttle and three surfaces in C (`mppi/`, `tools.cores.mppi`) on the CPU or through NVRTC on a CUDA card, the layout written by `tools/cores/defaults.py`; `blended` mixes the plan into the law's controls by a row's `plan` |
| se3mpc_batch | the planner's model: a sky's state on SE(3) (`observed`), a craft's constants and floor penalty (`constants`), the body points the floor can touch (`points`), cupy on a CUDA card or numpy (`backend`), and `Batch` the rollouts' numpy twin of `mppi_plane.c` |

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
