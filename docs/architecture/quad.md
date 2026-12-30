# Architecture: Quad

The quad on four coaxial boards: the frame in MuJoCo, the C core the quad
flies on, the action space, the flights as text, the race. The shared flight
stack: [aerodynamics](aerodynamics.md); the helicopter, the ornithopter and
the aerobat: [aircraft](aircraft.md); drawn: [views](views.md). Findings:
[quad](../findings/quad.md), [lines](../findings/lines.md),
[streams](../findings/streams.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/machine/aircraft`). A row here
says what the module does not.

| Where | Is |
| --- | --- |
| `machine/aircraft/quad` | a quad on four coaxial boards in MuJoCo, a 2 kg frame on four direct-drive 63100 rotors under 16x14 propellers, the boards on one 15-cell pack: the frame and on what the rotors turn; the `Sky` the other crafts' skies build on |
| `aero/` | a frame flown from a compiled intent (machine.aircraft.aerolisp's payload): the blend, oscillator and observers, the lift inside the constraints (aero.c), where the rotors' axis is asked and the torque there (aero_turn.c), the thrusts shared by an active set (aero_share.c); a choice a mask (aero_bits.h), no branch; host-tested; on the image behind device 14 (cmd_aero.c, `coaxial/devices/aero`) |
| `machine/aircraft/planned`, `raced` | a whole flight laid ahead as one line by its own time, and the row that flies the quad on it; the quad's course flight of its kept lap and its two ways at the ends |
| `host/tools/sim/` | leasttime (the least-time line a craft's pull flies), quad_figures (the quad's figures as a table of places), quad_lines (both lines laid, kept, held to their bounds and flown); quad_race (the quad's laps through fixed flights, a search over the law's constants); streams (a text's streams flown on aero/, ideal rotors; a hover asked from upsets) |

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
  `test_quad_course.py` the course on ideal rotors, its line held to its
  bounds; `test_sweep.py` the helicopter's and the ornithopter's sweep;
  `test_told.py` each craft told its figures, at any moment;
  `test_views_quad.py` and
  `test_views_quad_flight.py` the QUAD page on four stand-in boards;
  `test_views_flying.py` the crafts' flight in a process apart and the
  playback, never run ahead; `test_views_inset.py` the quad's camera on the
  gimbal in the corner.

## Aircraft RS485 Modbus RTU Drive, Servo & Avionics Bus Topology

![10 Mbit/s RS485 Modbus RTU aircraft drive, servo and avionics bus layout](aircraft_bus_layout.svg)
