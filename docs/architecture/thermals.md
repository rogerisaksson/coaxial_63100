# Architecture: Thermals

A board's heat: the observer and envelope the board runs, the switches'
junction in the drive's law, the network on the host, the
identification, and a drive's heat as kept by the robot's boards. The
board's thermal findings: [thermal](../findings/thermal.md); the quad's
boards in flight: [envelope](../findings/envelope.md).

Each module in its own words, as it stands:
`python -X utf8 docs/structure.py FOLDER` (`host/coaxial/draw`). A row here
says what the module does not.

| Where | Is |
| --- | --- |
| `thermal/` | the 20-node observer (thermal.c), the losses and the safe operating area's budget (thermal_power.c), the online identification (thermal_ident.c, the shadow model in thermal_ident_shadow.c), what a board is mounted in (thermal_app.c), and thermal_run.c stepping the observer, the identification and the envelope a slice at a time, the derate and the trip held - one code for the part, the stand-in and the emulated worlds; portable C11, device 8 (`coaxial/devices/thermal`) |
| `board/src/board_thermal.c` | the observer and envelope on the board's hardware: thermal_run.c's slices, the record laid (`board_thermal_cal.c`), the NTC handed to the drive's junction observer, WEP (war emergency power: the derate held at one for up to 2 s, the trip standing) |
| `drive/src/drive_thermal.c` | the switches' junction each PWM period in `drive_step`: a 3-node Cauer network (die, package, solder) on the NTC, the current the junction's ceiling allows over the next 25 ms, the ceiling 125 C raised to 175 C under WEP, the switching frequency lowered toward a quarter of nominal at low speed under load as the junction heats or WEP asks |
| `coaxial/model/` | thermal: the node network `thermal.c` runs, on the host; thermal_app: what a board is mounted in, `thermal_app.c` mirrored; rooms: the rooms a simulated or emulated board is laid in, and the tour through them |
| `coaxial/kalman/thermal_ident` | the online identification the board runs, `thermal_ident.c` mirrored; thermal_anchor beside the identification: the record's scales on the network, the NTC's element followed, the observer's anchor |
| `coaxial/simulated/thermal/` | the observer without a board: the board's own C beside a truth in a room (`world_heat.c`, `world_stand.c`) |
| `machine/body/heat` | the heat of a drive's board: four nodes (switch, laminate, stator, winding), the envelope's derate and trip, reported in the drive's reply; what a drive holds for ever (`held`); a craft's board's finned sink and the sink's fan (`step_board_cooling`) |
| `host/tools/thermal/` | calibrate, identify, validate, trace |
| `host/tools/cores/thermal.py` | the thermal core through ctypes: the observer, the identification and a ground truth |

- Suites: `test_thermal_core.py`, `test_thermal_app.py`,
  `test_native_heat.py` (the tour's rooms on native://),
  `test_views_thermal.py` (the THERMAL OBSERVER page).
