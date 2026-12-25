# Architecture: Aircraft

The crafts beside the quad under `machine/aircraft/`: the helicopter, the
ornithopter and the aerobat, a package each on the same parts. A craft's
`airframe` compiles the craft's text (`lisp/aircraft/<craft>.lisp`, or the
variant `COAXIAL_<KIND>` names) to the craft's numbers, card, drives and
MuJoCo XML; `sky` is the frame in MuJoCo, the quad's `Sky` stepped on the
drives' speeds and the servos' controls; `law` is the SO(3) `Core`,
`observer` the estimates the `Core` reads, `step` the law's pass on flat
arrays compiled to C (`tools.cores.bodied`). A pass:
`core.step(law, row, sky.state(), dt, reach)` answers the speeds and
controls `sky.step` flies. The top-level modules the crafts share: the
loops solved of a craft's blocks, the servos, the compiled law's layouts
and primitives, the aerobat's form the compiler reads. The quad:
[quad](quad.md); the flight stack the crafts fly on - texts, compiler,
kinematics, courses, wing, planner: [aerodynamics](aerodynamics.md).
Findings: [aircraft](../findings/aircraft.md),
[aerobat](../findings/aerobat.md).

| Module | Is |
| --- | --- |
| attitude | every flying text - each craft's and variant's, the quad's too - compiled to the text's own blocks, the pitch, roll and yaw loops solved (`solved`) beside the text's live stiffness and damping: the rows `tools/cores/designed.py` prints and `test_metacompiler_crafts.py` holds |
| solved | a craft's three loops solved of the craft's own blocks (`solver.loops`): the moments and slews the rotors, wings or surfaces and the servos give, tilt at the least of the ceilings, heading a rate loop on multirotors and an attitude loop on the 3D crafts; the impedance a `defvehicle` flies (`aeroblocks`), the quad's outer horizontal LQR (`compile`) |
| servoed | a craft's servos as bought (`library/servos.toml`, `machine.body.rc_servo`) between the law's controls and what the servos move: the helicopter's three swashplate servos in CCPM at 120 degrees and a tail pitch servo, the aerobat's elevator, ailerons and rudder (the throttle passed as asked), the ornithopter's four wing servos; each sky's `Rack`, the slews `polars` lays in the blocks `solved` reads |
| so3_pack | the compiled laws' flat float64 layouts - `mem` 63 base, 85 rotary (fed-forward acceleration, slewed course-gate rate and prior stunt flag held), 105 aerobat (fed-forward acceleration and prior stunt flag held), `inp` 63, `out` 14 (33 the aerobat's, the planner's handoff) - and the memoryview packers each `Core.step` runs between; `tag_of` a text's name, so each variant keeps a compiled library apart |
| so3_step | the branchless numpy SO(3) and flight-law primitives every compiled `step` shares: rotations, the attitude's error and torques, heading, climb, lean, the governor, stunts, the wind and spin observer, ground effect; every transcendental `machine.libm`'s, so traced C and Python agree bit for bit on every host |
| rotor_step | the passes the helicopter's and the ornithopter's compiled `step`s share, a craft's own numbers in a `Build`: the course and the plan's heading, the pull up, the pull along the floor planned or held, the pose asked - a stunt's or the smooth target's -, the torques, what `write_common` keeps |
| wing_step | `wingborne`'s branchless numpy twin on `machine.libm` and `so3_step` - the wing's lift, moments and Jacobian, the takeoff run, the flare, wing-borne attitude, the runway's line, the hover-wing blend - so `aerobat/step` compiles whole |
| aerobat_form | the aerobat's form, an Extra 300's measured off a model 21.9 units across: hull, cowl, canopy, wing, tail and gear; the wing area, tail arm and side area `compile` and `aerobat/airframe` take, what the page draws and what touches the runway (`extents`); outside the package so `compile` reads the form without importing the aerobat |

## Helicopter

| Module | Is |
| --- | --- |
| helicopter | the 3D helicopter: collective and cyclic on the swashplate, the tail rotor, stunts, on one 63100 drive turning the tail by a belt off the main gear; the numbers, `Core` and `Sky`, and the course card on the helicopter's own crossings (`course.craft_setup`) |
| helicopter/airframe | the helicopter's numbers compiled from `helicopter.lisp` - rotors, governor, impedance, observers, envelope, the card `helicopter_3d` -; the drive `MAIN` turning both rotors, the drive loads, the main rotor's thrust through inflow and edgewise lift and the rotor's drag torque, the tilt clearance geometry, the MuJoCo XML (canopy, disc, boom, fin, skids) |
| helicopter/form | a T-REX 700's form measured off a model 1.74 units across the rotor - rotor, head, blades, canopy, window, frame, fin -, drawn by `coaxial.graphics.helicopter` |
| helicopter/kit | the SO(3) law's pieces the helicopter, the ornithopter and the aerobat share: rotations, the attitude's error and torques, the heading's turn, stunt and hover targets, the wind and spin observer, the governor's speed, the `Answer` a pass returns; the `so3` part's constants |
| helicopter/law | the helicopter's `Core`: the observer, the outer setpoint on SE(3) (heading, lean, climb, the tilt cap keeping disc and fin off the floor), the inner SO(3) torques allocated to collective, cyclic and tail pitch at the governed speed; `step` the compiled pass, `step_py` the scalar reference |
| helicopter/observer | the helicopter's estimates a pass on - velocity, the push and the wind, spin and the turn on the frame - of the rotor's thrust model with ground effect, learning only aloft |
| helicopter/sky | the helicopter in MuJoCo, the quad's `Sky`: six command slots (two speeds, collective, two cyclic, tail pitch) through the servo rack, the drive spun under the rotors' loads (`pull.spin`), the rotor's thrust with ground effect, the tail's push, the rotor's drag torque; `_init_sky` the frame the ornithopter and the aerobat lay too |
| helicopter/step | the helicopter's law as one branchless numpy pass over `so3_pack`'s arrays, compiled to C by `tools.cores.bodied`, a library a text (`HELI_TAG`) |

## Ornithopter

| Module | Is |
| --- | --- |
| ornithopter | the Dune-style four-wing flapper, 2 kg on two 63100 drives, `FORE` and `AFT` a wing pair each on a crank: collective stroke and wing pitch pull upright or inverted, stroke-plane tilt pitches, differential stroke rolls, fore-aft twist yaws; the course card on the ornithopter's own crossings |
| ornithopter/airframe | the ornithopter's numbers compiled from `ornithopter.lisp`, the card `ornithopter_dune`; the two drives through the crank's gear, the drive loads, the wings' beat, stroke and fold (`wing_kinematics`), the flapping thrust through inflow and edgewise lift, the wings' drag, the MuJoCo XML (carapace, wing pairs, boom, V-tail, skids) |
| ornithopter/law | the ornithopter's `Core`: the observer, the outer setpoint on SE(3), the inner SO(3) torques allocated to stroke, stroke-plane tilt, differential stroke and fore-aft twist; the fore drive governed, the aft at a ratio of the fore's speed; `step` the compiled pass, `step_py` the scalar reference |
| ornithopter/observer | the ornithopter's estimates a pass on - velocity, the push and the wind, spin and the turn - of the flapping thrust model with ground effect, the beat's pitch rock taken out of the rates |
| ornithopter/sky | the ornithopter in MuJoCo, the helicopter's `Sky` on two drives: the wings' thrust with ground effect, the twist's yaw on the aft pair's speed, the wings' drag torque, the pairs' antiphase lift pulses a pitching moment at the beat |
| ornithopter/step | the ornithopter's law as one branchless numpy pass over `so3_pack`'s arrays, compiled to C by `tools.cores.bodied` |

## Aerobat

| Module | Is |
| --- | --- |
| aerobat | an Extra 300 on one 63100 drive, `PROP` the 17x8 tractor propeller, elevator, ailerons and rudder on servos: propwash over oversized surfaces gives attitude authority from zero airspeed, the ailerons holding the propeller's torque; hover, prop-hang, stunts and wing-borne flight |
| aerobat/airframe | the aerobat's numbers compiled from `aerobat.lisp`; the card - the routine `aerobat_3d` with the opening's knife pass and rolling harrier, prop-hang and poise at the runway's thresholds, the torque-roll, the circuit and the final (`opening`, `airfield`) -; the wing (`wingborne.Wing`, the side of the drawn form), the propeller's thrust through inflow and torque, the slipstream's pressure on the tail, the MuJoCo XML of the drawn boxes, propeller disc and wheels |
| aerobat/alloc | the aerobat's inner SE(3) allocation: the SO(3) torques less the wing's own moments (`Wing.trimmed`) onto elevator, ailerons and rudder in the slipstream, the propeller's speed for thrust and for the surfaces' authority, reversed thrust braking the roll-out; mixed with the planner's controls (`se3mpc.blended`) |
| aerobat/form | `aerobat_form` re-exported inside the package |
| aerobat/law | the aerobat's `Core`: hover and prop-hang, stunts, wing-borne flight nose first (`wingborne`) - the takeoff run, the wing's share of the attitude, the yaw onto the runway's line, the climb's margin in gusts -; the compiled pass, then the planner (`se3mpc.Mppi`) blended on a row's `plan`; `step_py` the scalar reference |
| aerobat/pose | the attitude `aerobat/law` asks a pass (`posed`): a stunt's, the takeoff run's, the hover's smooth target blended into the wing's; the roll about the nose on the wing, the height's loop on the wing (`path_pole`) |
| aerobat/observer | the aerobat's estimates a pass on - velocity, the push, the wind through the wing and on the fin, spin and the turn, the airframe's own moments known - and the law's ground and spin reads: tail and wing clearance, the tail's cushion and floor, the torque-roll's share, the gust margin, the flare onto the runway |
| aerobat/sky | the aerobat in MuJoCo, the helicopter's `Sky` on the propeller: thrust through the propeller's inflow, the surfaces' moments in the slipstream, the ailerons against the propeller's torque, the wing's forces a substep compiled by `tools.cores.bodied` (`wingborne.wing_substep`); at rest on the wheels at the runway's end |
| aerobat/step | the aerobat's SO(3) and wing-borne law as one branchless numpy pass - plan, attitude, allocation - over `so3_pack`'s aerobat layout, compiled to C by `tools.cores.bodied` |
| aerobat/step_pose | `aerobat/pose`'s branchless numpy twin, traced with the compiled pass (`attitude_np`): what the attitude asks and what the pass keeps of it (`Posed`) |
| aerobat/step_obs | the compiled aerobat pass's numpy helpers: the propeller's inflow, speed, torque and slipstream, tail clearance and cushion, the yaw onto the runway's line, the spin margin, the flare, the observer; `blend_mppi` the planner's controls mixed into the answer |

## Suites

- `test_helicopter.py`: the helicopter and the ornithopter in MuJoCo - the
  stunt routine, the wind observer and inverted hold, the course's laps, the
  manifests -, with the aerobat the crafts' boards and views.
- `test_aerobat.py`: the aerobat on the airfield, the routine and the gate
  course in wind, gusty landings, the torque-roll; every craft's variants
  flown to the landing, a process a text (`tools/sim/flights.py`).
- `test_compiled.py` (`cores_kit.check_craft_laws`): the three crafts'
  compiled `Core.step` bit for bit the numpy `step_arrays` and within
  1e-11 of the scalar `step_py` over multi-stage flights.
