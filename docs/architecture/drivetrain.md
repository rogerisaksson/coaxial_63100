# Architecture: Drivetrain

From the motor to the joint: the PMSM, the drive's law on the board, what
the drive turns through, the drives as bought, the buses the boards
share. A drive's heat: [thermals](thermals.md). Findings:
[drive](../findings/drive.md), [drives](../findings/drives.md),
[stacks](../findings/stacks.md), [demand](../findings/demand.md).

| Where | Is |
| --- | --- |
| `motor/` | pmsm (Motor, Parameters), constants (TWO_PI, RAD_S_PER_RPM and the host's other shared constants), catalog (PLATINUM_5230SL, BENCH_MOTOR), loads (Propeller), sysid; imports nothing here |
| `drive/` | the control law and a PMSM + inverter model, portable C11, host-tested: `drive_step(d, in, stage, out)` one PWM period in a mode (OFF, VOLT, HOLD with I/f where a speed is asked, SENSORLESS, POLARITY); the rotor observer, HF injection below `w_lo` and the back-EMF chain (`drive_observer.c`) above `w_hi`; the switches' junction (`drive_thermal.c`, [thermals](thermals.md)); defaults in `drive_defaults.h`, written by `host/tools/cores/defaults.py`; device 10 (`coaxial/devices/drive`) |
| `filter/` | the decimating anti-alias chain: a boxcar, up to four biquads, every Nth sample kept; designed on the host in `coaxial/acquire/bessel` |
| `ctrl/` | machine.rig.parts and a feedback in C, rows played; `ctrl_loop.c` that loop on a drive, device 12, ticked in the drive's sample - the part's (`board_ctrl.c`) and a stand-in's; host-tested |
| `coaxial/model/` | inverter (the power stage's numbers: the library's inverter, the bench's beside the library's), sensorless (what the measurements buy), blocks (the control loops as blocks on one bus, closing around `motor.pmsm`) |
| `coaxial/control/` | procedures on a rig: motion (stepper, servo, velocity), commission (the twelve steps; the fits in commission_fit, steps 4 to 7 in commission_verify), identify (a drive held as a stepper, swung at tones by the board's own loop, read) |
| `coaxial/kalman/observer` | the rotor observers, and which motor they watch |
| `host/tools/sim/` | the drive core on this host: montecarlo (the FOC loop, the jobs sharded on the relay), observer_run (the rotor observer against a motor); demand (the robot's drives against the loop's asks) |
| `host/tools/cores/drive.py` | the drive core through ctypes: a controller by name, a loop closed around a motor |

## machine/body, rig, senses

| Module | Is |
| --- | --- |
| body/drives | each joint kind's stack - motor, gearbox, inverter - as the robot's build names the parts from the library; each joint's drive sized, where the stack sits (`JOINTS`), the joint's travel, kt, peak, armature, backdrive and shock torque |
| body/mechatronics | the parts library as TOML (`library/`: motors, gearboxes, inverters, cells, servos, propellers, materials, control, world) and the robot's build of the library (`humanoids/`; `COAXIAL_ROBOT` names another build) |
| body/servos | each drive kind's servo - peak, stiffness, damping, armature - derived by `machine.body.compile` from subtree inertias, gravity levers and actuator stacks, the build's `[servo]` over the derived values |
| body/gearbox | each drive's gearbox: the rotor free across the play, the box wound up past the play, the link turned |
| body/linkage | the transmissions off a joint's axis: the ankle's rods, the trunk roll's four-bar, spurs, belts |
| body/structural | static compliance of the robot's skeleton, linkages and carbon ankle leaf; the chassis' masses |
| rig/rtu | Modbus RTU as the robot's buses speak the protocol: CRC-16, the frames a pass sends and a board answers |
| rig/buses | the boards on a bus a limb, a process each in lockstep with the world over a shared block, the host's frames bytes on a socket a bus |
| rig/bus_block | the memory a world shares with the buses' processes (`Block`): a field a view, by joint or by bus |
| senses/edge | the 5 extremity 10 Mbit/s RS485 Modbus RTU SIL buses (`LIMBS`, `BAUD`), the line's noise and bursts (`noise`, `burst`), the termination (`terminate`), the DC bus's common mode on the line (`couple`), a bus refusing past the robot's horizon (`held`), the drives off (`off`) |
| rig/layouts | the live bus and software diagrams (`bus_layout_svg`, `software_layout_svg`) |

- Suites: `test_drive_core.py`, `test_drive_observer.py`,
  `test_filter_core.py`, `test_ctrl_core.py`, `test_sensorless.py`,
  `test_buses.py`.

## Extremity RS485 Modbus RTU Bus Topology

![10 Mbit/s RS485 Modbus RTU extremity bus layout](bus_layout.svg)
