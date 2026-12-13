# Architecture: Aerodynamics

What flies, on one flight stack: intent as text, the kinematics in a vacuum,
figures as rows and routines as cards, the grounds; the airframes in MuJoCo,
each on 63100 drives. The quad and the C core the quad flies on:
[quad](quad.md). Findings: [aircraft](../findings/aircraft.md),
[envelope](../findings/envelope.md).

| Module | Is |
| --- | --- |
| compile | the crafts' static meta-compiler: `crafts.toml` and the parts library solved for each craft's and variant's blocks, pack, pull, kinematics and wing, cached under `.cache/compiled/` |
| aerolisp | flight intent as text - `(stream_inject ..)`: latent targets, a stiffness and a damping a mode, an oscillator, task constraints - compiled to aero/'s payloads, a stream laid over the one before; a vehicle's blocks by `defblock` and `use` |
| aeroblocks | AeroLisp's physical, dynamic and kinematic block schemas and their static scaling |
| polars | static aerodynamic polars, arena kinematics, rigid-body inertia and heatsink blocks |
| aerokin | the quad's kinematics in a vacuum, no branch: a row of `aerobatics`' setpoints and the flying frame to aero/'s payload - a collective, the tilt of the rotors' axis in the heading, the rates the turn gives |
| aerobatics | a figure a row of setpoints (`aerokin`'s), a routine a card of figures |
| grounds | the gates in the air and what stands about them; `world` the rotorcraft's, the grounds for the course and the airfield for the routines |
| airfield | the aerobat's runway, the course laid for a plane - an air gate, a limbo, a hoop, a slalom, a knife gate on one line of arcs flown by L1 - what stands about them |
| course | the gates among trees, houses and cars, a lap a line flown as rows; `flown` any laid line |
| sweep | the rotorcraft's sweep past the spectator before the figures, out down the runway and back past the spectator |
| helicopter | the 3D helicopter in MuJoCo: collective and cyclic swashplate, tail rotor, stunts; `airframe`, `form` a T-REX 700's measured form - drawn -, `sky`, `law`, `observer`, and `kit` the SO(3) law's pieces the three share |
| ornithopter | the Dune-style four-wing flapping ornithopter in MuJoCo: articulated wings, dive fold, stunts; `airframe`, `sky`, `law`, `observer` |
| aerobat | an Extra 300 in MuJoCo: prop-hang, high-deflection surfaces, stunts; `airframe`, `form` the measured form - drawn, and what touches the runway -, `sky`, `law`, `observer` |
| wingborne | a plane's wing and tail in the air, the run on wheels and the law wing-borne |
| se3mpc | a plane's flight on SE(3) by sampled predictive control on the airframe's own forces, `mppi/` in C |

- The texts: `aerodynamics.lisp`, `dynamics.lisp` and `kinematics.lisp`
  shared; `quadcopter.lisp`, `helicopter.lisp`, `ornithopter.lisp` and
  `aerobat.lisp` a craft each, `<craft>_heavy.lisp` and
  `quadcopter_15in.lisp` the variants on `crafts.toml`;
  `flights/<craft>.lisp` a craft's flights and the variants'.
- Drawn by `coaxial/graphics/<craft>.py`; flown on `terminal/views/<craft>/`
  and `show_<craft>.py` ([views](views.md)).
- `test_helicopter.py`: the helicopter and the ornithopter in MuJoCo, the
  three's boards and views; `test_aerobat.py`: the aerobat's routine on the
  airfield and the gate course in wind, every craft's variants flown.

## Aircraft Flight Stack & Real-Time SO(3) Control Architecture

![Aircraft flight stack and real-time SO(3) control architecture](aircraft_software_layout.svg)
