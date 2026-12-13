# Architecture: Quad

The quad on four coaxial boards: the frame in MuJoCo, the C core the quad
flies on, the action space, the flights as text, the race. The shared flight
stack: [aerodynamics](aerodynamics.md); the helicopter, the ornithopter and
the aerobat: [aircraft](aircraft.md); drawn: [views](views.md). Findings:
[quad](../findings/quad.md), [streams](../findings/streams.md).

| Where | Is |
| --- | --- |
| `machine/aircraft/quad` | a quad on four coaxial boards in MuJoCo, a 2 kg frame on four direct-drive 63100 rotors under 16x14 propellers, the boards on one 15-cell pack: the frame and on what the rotors turn; the `Sky` the other crafts' skies build on |
| `machine/aircraft/weather` | the air every craft flies through: a kind of weather at a time; wind, gusts and eddies |
| `machine/aircraft/senses` | what a craft's law reads of the frame: the board's IMU, an RTK receiver on the 10 Mbit RS485 bus, a star camera where the signal is lost; the live aircraft software & bus diagrams (`aircraft_software_layout_svg`, `aircraft_bus_layout_svg`) |
| `machine/aircraft/ins` | a craft's inertial navigation: the BNO085 gyro's offset, scale and cross-axis errors drawn on the datasheet's spreads, the offset taken out at rest on the ground, an error-state Kalman filter of 19 (speed, attitude, offset, the nine of scale and cross-axis, the magnetometer's heading offset) carried on the rates and the specific force and drawn in at each RTK speed fix, star-camera sight and magnetometer heading; the gyro `senses` reads |
| `machine/aircraft/gimbal` | a camera on a stabilised gimbal: the sight the world's, leant a little into a turn |
| `machine/aircraft/flightpack` | a craft's flight pack: the cells' volts by the charge left, the bus under the drives |
| `aero/` | a frame flown from a compiled intent (machine.aircraft.aerolisp's payload): the blend, oscillator and observers, the lift inside the constraints (aero.c), where the rotors' axis is asked and the torque there (aero_turn.c), the thrusts shared by an active set (aero_share.c); a choice a mask (aero_bits.h), no branch; host-tested; on the image behind device 14 (cmd_aero.c, `coaxial/devices/aero`) |
| `machine/aircraft/pull` | the quad's action space, no branch: a rotor's top on the clamp and on the link's volts, the four's on the pack's charge, the reach, the stage's watts - from motor, propeller and pack, the tables laid once |
| `machine/aircraft/intents` | the quad's flights as text, and each stream's seconds |
| `host/tools/sim/` | quad_race (the quad's laps through fixed flights, a search over the plan and the line); streams (a text's streams flown on aero/, ideal rotors; a hover asked from upsets) |
| `host/tools/cores/aero.py` | aero/ through ctypes, the core the firmware builds |

## Suites

- `test_aero_core.py` holds aero/ to form - no branch in the sources, no
  flag set from the data in the host's code -, the share to the best of
  every set of rotors held at an end, the impedance to the closed form in a
  vacuum, a wind told from a push (`aero_kit.py` the rig).
- `test_quad_streams.py`: the text's payloads and the power loop flown, a
  hover in the tour's air and from upsets, the page's routine and the course
  from their cards' rows.
- `test_quad_pull.py` holds the action space (`machine.aircraft.pull`) to
  the board's law on the stand-in: a rotor's top, reach and stage's watts,
  the four on the pack.
- `test_quad.py` the quad's routine and payloads on aero/;
  `test_quad_course.py` the course on ideal rotors; `test_sweep.py` the
  three rotorcraft's sweep; `test_views_quad.py` and
  `test_views_quad_flight.py` the QUAD page on four stand-in boards;
  `test_views_flying.py` the crafts' flight in a process apart and the
  playback, never run ahead; `test_views_inset.py` the quad's camera on the
  gimbal in the corner.

## Aircraft RS485 Modbus RTU Drive, Servo & Avionics Bus Topology

![10 Mbit/s RS485 Modbus RTU aircraft drive, servo and avionics bus layout](aircraft_bus_layout.svg)
